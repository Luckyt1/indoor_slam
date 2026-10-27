#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <bxi_nav_interfaces/srv/clear_terrain.hpp>
#include "map/freedom.hpp"

namespace {

using Cloud = map_processing::Cloud;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;
using ClearTerrain = bxi_nav_interfaces::srv::ClearTerrain;
using SteadyClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

std::string jsonString(const std::string & value) {
  std::ostringstream out;
  out << '"';
  for (const unsigned char byte : value) {
    if (byte == '"' || byte == '\\') {
      out << '\\' << static_cast<char>(byte);
    } else if (byte < 0x20) {
      out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
          << static_cast<unsigned int>(byte) << std::dec;
    } else {
      out << static_cast<char>(byte);
    }
  }
  out << '"';
  return out.str();
}

std::string snapshotTopic(const std::string & session_id) {
  std::ostringstream out;
  out << "/mapping/static_cloud/session_" << std::hex << std::setfill('0');
  for (const unsigned char byte : session_id) {
    out << std::setw(2) << static_cast<unsigned int>(byte);
  }
  return out.str();
}

Eigen::Isometry3d toEigen(const geometry_msgs::msg::Transform & transform) {
  const auto & q = transform.rotation;
  Eigen::Quaterniond rotation(q.w, q.x, q.y, q.z);
  const auto & t = transform.translation;
  if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-9 ||
      !std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z)) {
    throw std::runtime_error("TF contains an invalid translation or quaternion");
  }
  Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
  result.linear() = rotation.normalized().toRotationMatrix();
  result.translation() = Eigen::Vector3d(t.x, t.y, t.z);
  return result;
}

void validateCloud(const sensor_msgs::msg::PointCloud2 & cloud) {
  const auto row_bytes = static_cast<std::uint64_t>(cloud.width) * cloud.point_step;
  const auto data_bytes = static_cast<std::uint64_t>(cloud.height) * cloud.row_step;
  if (cloud.point_step == 0 || row_bytes > cloud.row_step || data_bytes > cloud.data.size()) {
    throw std::invalid_argument("invalid PointCloud2 dimensions");
  }
  for (const auto * name : {"x", "y", "z"}) {
    bool found = false;
    for (const auto & field : cloud.fields) {
      if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
          field.count == 1 && static_cast<std::uint64_t>(field.offset) + 4 <= cloud.point_step) {
        found = true;
        break;
      }
    }
    if (!found) throw std::invalid_argument("PointCloud2 requires float32 XYZ fields");
  }
}

class FreedomMappingNode : public rclcpp::Node {
 public:
  FreedomMappingNode() : Node("freedom_mapping") {
    declare_parameter<std::string>("session_id", "");
    declare_parameter<std::string>("base_pcd_path", "");
    declare_parameter<std::string>("target_frame", "odom");
    declare_parameter<std::string>("sensor_frame", "lidar_mapping");
    declare_parameter<std::string>("output_path", "/tmp/scans.pcd");
    const auto input_topic = declare_parameter<std::string>("input_topic", "/cloud_registered");
    declare_parameter<double>("sensor.min_range", 0.2);
    declare_parameter<double>("sensor.max_range", 20.0);
    declare_parameter<double>("sensor.min_z", -4.0);
    declare_parameter<double>("sensor.max_z", 4.0);
    declare_parameter<double>("freedom.sub_voxel_size", 0.05);
    declare_parameter<int>("freedom.counts_to_free", 3);
    declare_parameter<int>("freedom.counts_to_revert", 20);
    declare_parameter<int>("freedom.num_threads", 2);
    process_hz_ = declare_parameter<double>("process_hz", 5.0);
    const double snapshot_hz = declare_parameter<double>("snapshot_hz", 2.0);
    tf_timeout_sec_ = declare_parameter<double>("tf_timeout_sec", 0.05);
    if (!std::isfinite(process_hz_) || process_hz_ <= 0.0 || process_hz_ > 5.0 ||
        !std::isfinite(snapshot_hz) || snapshot_hz <= 0.0 || snapshot_hz > 2.0 ||
        !std::isfinite(tf_timeout_sec_) || tf_timeout_sec_ < 0.0 || tf_timeout_sec_ > 1.0) {
      throw std::invalid_argument("invalid processing, snapshot, or TF timeout rate");
    }

    callbacks_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    // The separate listener executor allows exact-stamp TF to arrive while a cloud waits.
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, true);
    rclcpp::SubscriptionOptions options;
    options.callback_group = callbacks_;
    input_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      input_topic, rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&FreedomMappingNode::onCloud, this, std::placeholders::_1), options);
    start_ = create_service<Trigger>(
      "/freedom/mapping/start", std::bind(&FreedomMappingNode::onStart, this,
      std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, callbacks_);
    pause_ = create_service<SetBool>(
      "/freedom/mapping/pause", std::bind(&FreedomMappingNode::onPause, this,
      std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, callbacks_);
    save_ = create_service<Trigger>(
      "/freedom/mapping/save", std::bind(&FreedomMappingNode::onSave, this,
      std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, callbacks_);
    cancel_ = create_service<Trigger>(
      "/freedom/mapping/cancel", std::bind(&FreedomMappingNode::onCancel, this,
      std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, callbacks_);
    clear_ = create_service<ClearTerrain>(
      "/freedom/mapping/clear_terrain", std::bind(&FreedomMappingNode::onClear, this,
      std::placeholders::_1, std::placeholders::_2), rmw_qos_profile_services_default, callbacks_);
    snapshot_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / snapshot_hz),
      [this]() {if (processor_) publishSnapshot();}, callbacks_);
    diagnostics_timer_ = create_wall_timer(5s, [this]() {logDiagnostics();}, callbacks_);
  }

 private:
  map_processing::FreedomConfig config() const {
    map_processing::FreedomConfig result;
    result.sensor_min_range = get_parameter("sensor.min_range").as_double();
    result.sensor_max_range = get_parameter("sensor.max_range").as_double();
    result.sensor_min_z = get_parameter("sensor.min_z").as_double();
    result.sensor_max_z = get_parameter("sensor.max_z").as_double();
    result.sub_voxel_size = get_parameter("freedom.sub_voxel_size").as_double();
    result.counts_to_free = get_parameter("freedom.counts_to_free").as_int();
    result.counts_to_revert = get_parameter("freedom.counts_to_revert").as_int();
    result.num_threads = get_parameter("freedom.num_threads").as_int();
    return result;
  }

  std::string metadata() const {
    std::ostringstream out;
    out << "{\"session_id\":" << jsonString(session_id_)
        << ",\"frame_id\":" << jsonString(target_frame_)
        << ",\"stamp_ns\":" << snapshot_stamp_ns_
        << ",\"revision\":" << revision_
        << ",\"point_count\":" << snapshot_.size()
        << ",\"output_path\":" << jsonString(output_path_)
        << ",\"snapshot_topic\":" << jsonString(snapshot_topic_) << '}';
    return out.str();
  }

  void onStart(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    try {
      const auto session = get_parameter("session_id").as_string();
      const auto frame = get_parameter("target_frame").as_string();
      const auto sensor = get_parameter("sensor_frame").as_string();
      const auto output = get_parameter("output_path").as_string();
      const auto base = get_parameter("base_pcd_path").as_string();
      if (session.empty() || frame.empty() || sensor.empty() || frame.front() == '/' ||
          sensor.front() == '/' || !std::filesystem::path(output).is_absolute() ||
          std::filesystem::path(output).filename().empty()) {
        throw std::invalid_argument("session, TF frames, and absolute output_path are required");
      }
      if (used_sessions_.count(session) != 0) {
        throw std::invalid_argument("session_id has already been used; start requires a new id");
      }
      if (!base.empty() && std::filesystem::path(base).lexically_normal() ==
          std::filesystem::path(output).lexically_normal()) {
        throw std::invalid_argument("output_path must not overwrite the parent PCD");
      }
      auto processor = std::make_unique<map_processing::FreedomProcessor>(config());
      Cloud seed;
      if (!base.empty()) {
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(base, seed) < 0 || seed.empty()) {
          throw std::runtime_error("cannot load nonempty parent PCD: " + base);
        }
        processor->seedStaticMap(seed);
        seed = processor->process(Cloud{}, Eigen::Isometry3d::Identity());
        if (seed.empty()) throw std::runtime_error("parent PCD has no valid static points");
      }
      const auto topic = snapshotTopic(session);
      auto publisher = create_publisher<sensor_msgs::msg::PointCloud2>(
        topic, rclcpp::QoS(1).reliable().transient_local());
      // Commit only after parameter validation and seeding succeed. No old processor
      // callback can interleave with this service or the forced first snapshot.
      processor_ = std::move(processor);
      publisher_ = std::move(publisher);
      session_id_ = session;
      target_frame_ = frame;
      sensor_frame_ = sensor;
      output_path_ = output;
      snapshot_topic_ = topic;
      used_sessions_.insert(session);
      snapshot_ = std::move(seed);
      accept_after_ns_ = now().nanoseconds();
      snapshot_stamp_ns_ = accept_after_ns_;
      last_processed_stamp_ns_ = 0;
      last_attempt_ = SteadyClock::time_point{};
      revision_ = 0;
      paused_ = false;
      frozen_ = false;
      saved_metadata_.clear();
      input_count_ = processed_count_ = tf_skips_ = stale_skips_ = error_count_ = 0;
      processing_ms_ = 0.0;
      publishSnapshot();
      response->success = true;
      response->message = metadata();
      RCLCPP_INFO(get_logger(), "FreeDOM started: %s", response->message.c_str());
    } catch (const std::exception & error) {
      response->success = false;
      response->message = error.what();
    }
  }

  void onPause(const SetBool::Request::SharedPtr request, SetBool::Response::SharedPtr response) {
    if (!processor_ || frozen_) {
      response->message = "no mutable mapping session";
      return;
    }
    if (paused_ && !request->data) {
      accept_after_ns_ = now().nanoseconds();
      last_attempt_ = SteadyClock::time_point{};
    }
    paused_ = request->data;
    publishSnapshot();
    response->success = true;
    response->message = metadata();
  }

  void onSave(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    if (!processor_) {
      response->message = "no mapping session";
      return;
    }
    if (!saved_metadata_.empty()) {
      response->success = true;
      response->message = saved_metadata_;
      return;
    }
    // Even failed I/O leaves this exact completed snapshot frozen for retry.
    frozen_ = true;
    publishSnapshot();
    std::filesystem::path temporary;
    try {
      if (snapshot_.empty()) throw std::runtime_error("filtered snapshot is empty; raw fallback forbidden");
      const std::filesystem::path output(output_path_);
      std::filesystem::create_directories(output.parent_path());
      temporary = output;
      temporary += ".freedom-" + std::to_string(SteadyClock::now().time_since_epoch().count()) + ".tmp";
      if (pcl::io::savePCDFileBinary(temporary.string(), snapshot_) < 0) {
        throw std::runtime_error("cannot write filtered PCD");
      }
      std::filesystem::rename(temporary, output);
      saved_metadata_ = metadata();
      response->success = true;
      response->message = saved_metadata_;
      RCLCPP_INFO(get_logger(), "FreeDOM saved: %s", response->message.c_str());
    } catch (const std::exception & error) {
      if (!temporary.empty()) {
        std::error_code ignored;
        std::filesystem::remove(temporary, ignored);
      }
      response->message = error.what();
    }
  }

  void onCancel(const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response) {
    processor_.reset();
    snapshot_.clear();
    snapshot_stamp_ns_ = now().nanoseconds();
    ++revision_;
    frozen_ = true;
    paused_ = false;
    saved_metadata_.clear();
    publishSnapshot();
    response->success = true;
    response->message = metadata();
  }

  void onClear(const ClearTerrain::Request::SharedPtr request,
               ClearTerrain::Response::SharedPtr response) {
    if (!processor_ || frozen_ || !std::isfinite(request->radius) || request->radius <= 0.0F) {
      response->message = "clear requires a mutable session and positive finite radius";
      return;
    }
    try {
      const auto pose = tf_buffer_->lookupTransform(
        target_frame_, "base_link", tf2::TimePointZero, tf2::durationFromSec(tf_timeout_sec_));
      const auto center = toEigen(pose.transform).translation().head<2>().eval();
      snapshot_ = processor_->clearRadius(center, request->radius);
      snapshot_stamp_ns_ = now().nanoseconds();
      // A queued scan acquired before the clear must not immediately restore it.
      accept_after_ns_ = snapshot_stamp_ns_;
      last_attempt_ = SteadyClock::time_point{};
      ++revision_;
      publishSnapshot();
      response->success = true;
      response->message = metadata();
    } catch (const std::exception & error) {
      response->message = error.what();
    }
  }

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
    if (!processor_ || paused_ || frozen_) return;
    ++input_count_;
    if (message->header.stamp.sec < 0 || message->header.stamp.nanosec >= 1000000000U) {
      ++stale_skips_;
      return;
    }
    const rclcpp::Time stamp(message->header.stamp, get_clock()->get_clock_type());
    const auto stamp_ns = stamp.nanoseconds();
    if (stamp_ns == 0 || stamp_ns < accept_after_ns_ || stamp_ns <= last_processed_stamp_ns_) {
      ++stale_skips_;
      return;
    }
    const auto started = SteadyClock::now();
    if (last_attempt_ != SteadyClock::time_point{} &&
        std::chrono::duration<double>(started - last_attempt_).count() < 1.0 / process_hz_) return;
    last_attempt_ = started;
    try {
      if (message->header.frame_id.empty()) throw std::invalid_argument("cloud frame_id is empty");
      validateCloud(*message);
      const auto timeout = rclcpp::Duration::from_seconds(tf_timeout_sec_);
      const auto map_from_sensor = toEigen(tf_buffer_->lookupTransform(
        target_frame_, sensor_frame_, stamp, timeout).transform);
      const auto map_from_cloud = message->header.frame_id == target_frame_
        ? Eigen::Isometry3d::Identity()
        : toEigen(tf_buffer_->lookupTransform(
            target_frame_, message->header.frame_id, stamp, timeout).transform);
      Cloud source, sensor_cloud;
      pcl::fromROSMsg(*message, source);
      // Registered points are already in odom/map. Undo the exact LiDAR pose,
      // including extrinsics and roll/pitch, before FreeDOM generates rays.
      const Eigen::Matrix4f sensor_from_cloud =
        (map_from_sensor.inverse() * map_from_cloud).matrix().cast<float>();
      pcl::transformPointCloud(source, sensor_cloud, sensor_from_cloud);
      snapshot_ = processor_->process(sensor_cloud, map_from_sensor);
      snapshot_stamp_ns_ = stamp_ns;
      last_processed_stamp_ns_ = stamp_ns;
      ++revision_;
      ++processed_count_;
      processing_ms_ = std::chrono::duration<double, std::milli>(SteadyClock::now() - started).count();
    } catch (const tf2::TransformException & error) {
      ++tf_skips_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "FreeDOM exact-stamp TF unavailable: %s", error.what());
    } catch (const std::exception & error) {
      ++error_count_;
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
        "FreeDOM rejected cloud: %s", error.what());
    }
  }

  void publishSnapshot() {
    if (!publisher_) return;
    sensor_msgs::msg::PointCloud2 message;
    pcl::toROSMsg(snapshot_, message);
    message.header.frame_id = target_frame_;
    message.header.stamp = rclcpp::Time(snapshot_stamp_ns_, get_clock()->get_clock_type());
    publisher_->publish(message);
  }

  void logDiagnostics() const {
    if (session_id_.empty()) return;
    RCLCPP_INFO(get_logger(),
      "FreeDOM session=%s active=%d paused=%d frozen=%d input=%llu processed=%llu "
      "tf_skips=%llu stale_skips=%llu errors=%llu points=%zu revision=%llu process_ms=%.2f",
      session_id_.c_str(), processor_ != nullptr, paused_, frozen_,
      static_cast<unsigned long long>(input_count_),
      static_cast<unsigned long long>(processed_count_),
      static_cast<unsigned long long>(tf_skips_), static_cast<unsigned long long>(stale_skips_),
      static_cast<unsigned long long>(error_count_), snapshot_.size(),
      static_cast<unsigned long long>(revision_), processing_ms_);
  }

  rclcpp::CallbackGroup::SharedPtr callbacks_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr input_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Service<Trigger>::SharedPtr start_, save_, cancel_;
  rclcpp::Service<SetBool>::SharedPtr pause_;
  rclcpp::Service<ClearTerrain>::SharedPtr clear_;
  rclcpp::TimerBase::SharedPtr snapshot_timer_, diagnostics_timer_;
  std::unique_ptr<map_processing::FreedomProcessor> processor_;
  Cloud snapshot_;
  std::unordered_set<std::string> used_sessions_;
  std::string session_id_, target_frame_, sensor_frame_, output_path_, snapshot_topic_, saved_metadata_;
  int64_t accept_after_ns_{0}, snapshot_stamp_ns_{0}, last_processed_stamp_ns_{0};
  uint64_t revision_{0}, input_count_{0}, processed_count_{0}, tf_skips_{0}, stale_skips_{0}, error_count_{0};
  double process_hz_{5.0}, tf_timeout_sec_{0.05}, processing_ms_{0.0};
  SteadyClock::time_point last_attempt_{};
  bool paused_{false}, frozen_{false};
};

}  // namespace

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<FreedomMappingNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("freedom_mapping"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
