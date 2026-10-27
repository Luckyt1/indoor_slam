// Copyright 2026 The small_gicp_relocalization contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// SPDX-License-Identifier: Apache-2.0
// Records sensor-centred Scan Context keyframes alongside an immutable PCD map.

#include <Eigen/Geometry>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "small_gicp_relocalization/scan_context.hpp"

namespace sc = small_gicp_relocalization::scan_context;

namespace
{

std::string jsonString(const std::string & value)
{
  std::ostringstream out;
  out << '"';
  for (const unsigned char c : value) {
    if (c == '"' || c == '\\') {
      out << '\\' << static_cast<char>(c);
    } else if (c < 0x20) {
      out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << unsigned(c)
          << std::dec;
    } else {
      out << static_cast<char>(c);
    }
  }
  out << '"';
  return out.str();
}

Eigen::Isometry3d toEigen(const geometry_msgs::msg::Transform & transform)
{
  const auto & q = transform.rotation;
  const auto & p = transform.translation;
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-9 ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
  {
    throw std::invalid_argument("invalid Scan Context TF");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = rotation.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  return result;
}

void validateCloud(const sensor_msgs::msg::PointCloud2 & cloud)
{
  const auto count = std::uint64_t(cloud.width) * cloud.height;
  if (count > 1000000 || cloud.point_step == 0 ||
    std::uint64_t(cloud.width) * cloud.point_step > cloud.row_step ||
    std::uint64_t(cloud.height) * cloud.row_step > cloud.data.size())
  {
    throw std::invalid_argument("invalid Scan Context cloud dimensions");
  }
  for (const auto * name : {"x", "y", "z"}) {
    bool found = false;
    for (const auto & field : cloud.fields) {
      found |= field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
        field.count == 1 && std::uint64_t(field.offset) + sizeof(float) <= cloud.point_step;
    }
    if (!found) {
      throw std::invalid_argument("Scan Context requires float32 XYZ fields");
    }
  }
}

class ScanContextMappingNode : public rclcpp::Node
{
public:
  ScanContextMappingNode()
  : Node("scan_context_mapping")
  {
    declare_parameter<std::string>("session_id", "");
    declare_parameter<std::string>("base_pcd_path", "");
    declare_parameter<std::string>("target_frame", "odom");
    declare_parameter<std::string>("output_path", "/tmp/scans.pcd");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    const auto topic = declare_parameter<std::string>("input_topic", "/cloud_registered_body");
    config_.rings = declare_parameter<int>("scan_context_rings", 20);
    config_.sectors = declare_parameter<int>("scan_context_sectors", 60);
    config_.min_radius = declare_parameter<double>("scan_context_min_radius", 0.5);
    config_.max_radius = declare_parameter<double>("scan_context_max_radius", 20.0);
    config_.min_height = declare_parameter<double>("scan_context_min_height", -2.0);
    config_.max_height = declare_parameter<double>("scan_context_max_height", 4.0);
    config_.min_points = declare_parameter<int>("scan_context_min_points", 100);
    config_.min_occupied_sectors = declare_parameter<int>("scan_context_min_sectors", 10);
    keyframe_distance_ = declare_parameter<double>("keyframe_distance", 0.6);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle_degrees", 12.0) *
      std::acos(-1.0) / 180.0;
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.05);
    sc::validateConfig(config_);
    if (odom_frame_.empty() || !std::isfinite(keyframe_distance_) || keyframe_distance_ <= 0.0 ||
      !std::isfinite(keyframe_angle_) || keyframe_angle_ <= 0.0 ||
      !std::isfinite(tf_timeout_) || tf_timeout_ < 0.0 || tf_timeout_ > 1.0)
    {
      throw std::invalid_argument("invalid Scan Context recorder configuration");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      topic, rclcpp::SensorDataQoS().keep_last(2),
      std::bind(&ScanContextMappingNode::onCloud, this, std::placeholders::_1));
    start_service_ = create_service<Trigger>(
      "/scan_context/mapping/start",
      std::bind(&ScanContextMappingNode::onStart, this, std::placeholders::_1,
      std::placeholders::_2));
    pause_service_ = create_service<SetBool>(
      "/scan_context/mapping/pause",
      std::bind(&ScanContextMappingNode::onPause, this, std::placeholders::_1,
      std::placeholders::_2));
    save_service_ = create_service<Trigger>(
      "/scan_context/mapping/save",
      std::bind(&ScanContextMappingNode::onSave, this, std::placeholders::_1,
      std::placeholders::_2));
    cancel_service_ = create_service<Trigger>(
      "/scan_context/mapping/cancel",
      std::bind(&ScanContextMappingNode::onCancel, this, std::placeholders::_1,
      std::placeholders::_2));
  }

private:
  using Trigger = std_srvs::srv::Trigger;
  using SetBool = std_srvs::srv::SetBool;
  enum class State {Idle, Running, Paused, Frozen};

  std::string metadata() const
  {
    std::ostringstream out;
    out << "{\"session_id\":" << jsonString(session_id_)
        << ",\"frame_id\":" << jsonString(target_frame_)
        << ",\"output_path\":" << jsonString(output_path_)
        << ",\"descriptor_path\":" << jsonString(sc::databasePath(output_path_))
        << ",\"keyframes\":" << database_.keyframes.size()
        << ",\"stamp_ns\":" << last_stamp_ns_ << '}';
    return out.str();
  }

  void onStart(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
  {
    try {
      const auto session_id = get_parameter("session_id").as_string();
      const auto target_frame = get_parameter("target_frame").as_string();
      const auto output_path = get_parameter("output_path").as_string();
      const auto base_path = get_parameter("base_pcd_path").as_string();
      if (session_id.empty() || target_frame.empty() || output_path.empty()) {
        throw std::invalid_argument("session_id, target_frame and output_path are required");
      }
      if (state_ != State::Idle && session_id == session_id_) {
        if (target_frame != target_frame_ || output_path != output_path_ || base_path != base_path_) {
          throw std::runtime_error("cannot reconfigure an existing Scan Context session");
        }
        response->success = true;
        response->message = metadata();
        return;
      }
      if (state_ == State::Running || state_ == State::Paused) {
        throw std::runtime_error("cancel the active Scan Context session before starting another");
      }
      sc::Database next;
      next.config = config_;
      if (!base_path.empty()) {
        try {
          next = sc::loadDatabase(sc::databasePath(base_path), base_path);
        } catch (const std::exception & exc) {
          RCLCPP_WARN(get_logger(), "Parent map has no usable SC database: %s. "
            "Only newly observed places will support automatic localization.", exc.what());
        }
      }
      database_ = std::move(next);
      session_id_ = session_id;
      target_frame_ = target_frame;
      output_path_ = output_path;
      base_path_ = base_path;
      window_.clear();
      last_keyframe_.reset();
      last_stamp_ns_ = 0;
      last_keyframe_stamp_ns_ = 0;
      session_start_ns_ = now().nanoseconds();
      saved_metadata_.clear();
      state_ = State::Running;
      response->success = true;
      response->message = metadata();
      RCLCPP_INFO(get_logger(), "Recording SC session %s in %s (%zu inherited keyframes)",
        session_id_.c_str(), target_frame_.c_str(), database_.keyframes.size());
    } catch (const std::exception & exc) {
      response->success = false;
      response->message = exc.what();
    }
  }

  void onPause(const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response)
  {
    if (state_ == State::Idle) {
      response->success = false;
      response->message = "no active Scan Context session";
      return;
    }
    if (state_ == State::Frozen) {
      response->success = request->data;
      response->message = request->data ? metadata() : "the Scan Context snapshot is frozen";
      return;
    }
    state_ = request->data ? State::Paused : State::Running;
    window_.clear();
    // Do not accept queued frames from before resume as fresh observations.
    session_start_ns_ = now().nanoseconds();
    response->success = true;
    response->message = metadata();
  }

  void onSave(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
  {
    if (state_ == State::Idle) {
      response->success = false;
      response->message = "no Scan Context session to save";
      return;
    }
    state_ = State::Frozen;
    window_.clear();
    try {
      if (saved_metadata_.empty()) {
        sc::saveDatabase(sc::databasePath(output_path_), database_, output_path_);
        saved_metadata_ = metadata();
      } else {
        // Idempotent retries may not silently rebind a frozen database to a
        // different PCD that another session or process wrote at the same path.
        (void)sc::loadDatabase(sc::databasePath(output_path_), output_path_);
      }
      response->success = true;
      response->message = saved_metadata_;
      if (database_.keyframes.empty()) {
        RCLCPP_WARN(get_logger(), "Saved an empty SC database; this map requires a manual initial pose");
      }
    } catch (const std::exception & exc) {
      response->success = false;
      response->message = exc.what();
    }
  }

  void onCancel(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
  {
    state_ = State::Idle;
    database_.keyframes.clear();
    window_.clear();
    last_keyframe_.reset();
    saved_metadata_.clear();
    session_id_.clear();
    response->success = true;
    response->message = "Scan Context recording cancelled";
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    if (state_ != State::Running || msg->header.frame_id.empty()) {
      return;
    }
    try {
      const rclcpp::Time stamp(msg->header.stamp, get_clock()->get_clock_type());
      if (stamp.nanoseconds() <= 0 || stamp.nanoseconds() < session_start_ns_ ||
        stamp.nanoseconds() <= last_stamp_ns_)
      {
        return;
      }
      validateCloud(*msg);
      const auto odom_T_body = toEigen(tf_buffer_->lookupTransform(
        odom_frame_, msg->header.frame_id, stamp,
        rclcpp::Duration::from_seconds(tf_timeout_)).transform);
      Eigen::Isometry3d target_T_odom = Eigen::Isometry3d::Identity();
      if (target_frame_ != odom_frame_) {
        target_T_odom = toEigen(tf_buffer_->lookupTransform(
          target_frame_, odom_frame_, stamp,
          rclcpp::Duration::from_seconds(tf_timeout_)).transform);
      }
      pcl::PointCloud<pcl::PointXYZ> cloud;
      pcl::fromROSMsg(*msg, cloud);
      std::vector<Eigen::Vector3f> points;
      points.reserve(cloud.size());
      for (const auto & p : cloud) {
        if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z)) {
          points.emplace_back(p.x, p.y, p.z);
        }
      }
      window_.add(points, odom_T_body, stamp.nanoseconds());
      last_stamp_ns_ = stamp.nanoseconds();
      if (last_keyframe_stamp_ns_ != 0 && last_stamp_ns_ - last_keyframe_stamp_ns_ < 500000000) {
        return;
      }
      const auto query = window_.query(database_.config);
      if (!query) {
        return;
      }
      const auto pose = target_T_odom * query->odom_T_anchor;
      if (last_keyframe_) {
        const double distance = (pose.translation() - last_keyframe_->translation()).norm();
        const double angle = Eigen::AngleAxisd(last_keyframe_->linear().transpose() * pose.linear()).angle();
        if (distance < keyframe_distance_ && angle < keyframe_angle_) {
          return;
        }
      }
      // Keep recording inside both on-disk limits, including when an inherited
      // database uses a denser descriptor than the default 20 x 60 matrix.
      const auto cells = static_cast<std::size_t>(database_.config.rings) * database_.config.sectors;
      const auto capacity = std::min<std::size_t>(20000, 24000000 / cells);
      if (database_.keyframes.size() >= capacity) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 10000,
          "SC keyframe capacity reached; retaining existing keyframes");
        return;
      }
      database_.keyframes.push_back({pose, query->descriptor});
      last_keyframe_ = pose;
      last_keyframe_stamp_ns_ = query->stamp_ns;
    } catch (const std::exception & exc) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Skipping SC observation: %s", exc.what());
    }
  }

  State state_ = State::Idle;
  sc::Config config_;
  sc::Database database_;
  sc::ScanWindow window_;
  std::optional<Eigen::Isometry3d> last_keyframe_;
  std::string session_id_, target_frame_, odom_frame_, output_path_, base_path_, saved_metadata_;
  double keyframe_distance_ = 0.6, keyframe_angle_ = 0.0, tf_timeout_ = 0.05;
  std::int64_t session_start_ns_ = 0, last_stamp_ns_ = 0, last_keyframe_stamp_ns_ = 0;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Service<Trigger>::SharedPtr start_service_, save_service_, cancel_service_;
  rclcpp::Service<SetBool>::SharedPtr pause_service_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanContextMappingNode>());
  rclcpp::shutdown();
  return 0;
}
