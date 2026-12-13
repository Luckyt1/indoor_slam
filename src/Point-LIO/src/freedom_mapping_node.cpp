#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <livox_ros_driver2/msg/custom_msg.hpp>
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
using LivoxCloud = livox_ros_driver2::msg::CustomMsg;
using Trigger = std_srvs::srv::Trigger;
using SetBool = std_srvs::srv::SetBool;
using ClearTerrain = bxi_nav_interfaces::srv::ClearTerrain;
using SteadyClock = std::chrono::steady_clock;
using namespace std::chrono_literals;

constexpr auto kLeftTfWait = 500ms;
constexpr double kScanStampToleranceNs = 2'000'000.0;

struct InputState {
  int64_t stamp_ns{0};
  double next_attempt_ns{0.0};
  SteadyClock::time_point last_attempt{};
};

struct PendingLeftScan {
  LivoxCloud::ConstSharedPtr message;
  rclcpp::Time start;
  rclcpp::Time end;
  SteadyClock::time_point received;
};

Eigen::Isometry3d lidarMount(const std::vector<double> & xyz, const std::vector<double> & rpy) {
  if (xyz.size() != 3 || rpy.size() != 3 ||
      !Eigen::Map<const Eigen::Vector3d>(xyz.data()).allFinite() ||
      !Eigen::Map<const Eigen::Vector3d>(rpy.data()).allFinite()) {
    throw std::invalid_argument("valid left_xyz and left_rpy calibration is required");
  }
  Eigen::Isometry3d mount = Eigen::Isometry3d::Identity();
  mount.translation() = Eigen::Map<const Eigen::Vector3d>(xyz.data());
  mount.linear() = (Eigen::AngleAxisd(rpy[2], Eigen::Vector3d::UnitZ()) *
                    Eigen::AngleAxisd(rpy[1], Eigen::Vector3d::UnitY()) *
                    Eigen::AngleAxisd(rpy[0], Eigen::Vector3d::UnitX())).toRotationMatrix();
  return mount;
}

bool keepHalf(const Eigen::Vector3d & point, const Eigen::Vector3d & origin, bool left) {
  if (!point.allFinite() || (point.y() >= 0.0) != left) return false;
  const double outward = left ? point.y() - origin.y() : origin.y() - point.y();
  // Preserve the Car2 mapping self-filter extent and mirror it at the left mount.
  return std::abs(point.x() - origin.x()) > 0.40 || outward > 0.20;
}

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
    const auto left_topic = declare_parameter<std::string>("left_input_topic", "");
    const auto left_xyz = declare_parameter("left_xyz", std::vector<double>{});
    const auto left_rpy = declare_parameter("left_rpy", std::vector<double>{});
    if (!left_topic.empty()) base_from_left_ = lidarMount(left_xyz, left_rpy);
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
    if (!std::isfinite(process_hz_) || process_hz_ <= 0.0 || process_hz_ > 10.0 ||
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
    if (!left_topic.empty()) {
      left_input_ = create_subscription<LivoxCloud>(
        left_topic, rclcpp::SensorDataQoS().keep_last(1),
        std::bind(&FreedomMappingNode::onLeftCloud, this, std::placeholders::_1), options);
      left_timer_ = create_wall_timer(20ms, [this]() {processPendingLeft();}, callbacks_);
    }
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
      right_state_ = {};
      left_state_ = {};
      pending_left_.clear();
      revision_ = 0;
      paused_ = false;
      frozen_ = false;
      saved_metadata_.clear();
      input_count_ = processed_count_ = tf_skips_ = stale_skips_ = error_count_ = 0;
      left_processed_count_ = left_tf_expired_ = 0;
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
      right_state_ = {};
      left_state_ = {};
    }
    paused_ = request->data;
    if (paused_) pending_left_.clear();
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
    pending_left_.clear();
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
    pending_left_.clear();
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
      right_state_ = {};
      left_state_ = {};
      pending_left_.clear();
      ++revision_;
      publishSnapshot();
      response->success = true;
      response->message = metadata();
    } catch (const std::exception & error) {
      response->message = error.what();
    }
  }

  bool beginScan(const builtin_interfaces::msg::Time & stamp, InputState & input) {
    if (!processor_ || paused_ || frozen_) return false;
    ++input_count_;
    const auto ns = static_cast<int64_t>(stamp.sec) * 1000000000 + stamp.nanosec;
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000U ||
        ns == 0 || ns < accept_after_ns_ || ns <= input.stamp_ns) {
      ++stale_skips_;
      return false;
    }
    // Keep the sampling phase in sensor time so callback jitter cannot skip a frame at the boundary.
    const double period_ns = 1e9 / process_hz_;
    const double scan_ns = static_cast<double>(ns);
    if (scan_ns + kScanStampToleranceNs < input.next_attempt_ns) return false;
    if (input.next_attempt_ns == 0.0 || scan_ns - input.next_attempt_ns >= period_ns) {
      input.next_attempt_ns = scan_ns;
    }
    input.next_attempt_ns += period_ns;
    input.last_attempt = SteadyClock::now();
    return true;
  }

  void integrate(const Cloud & cloud, const Eigen::Isometry3d & pose, int64_t stamp_ns,
                 InputState & input, SteadyClock::time_point started, int64_t duration_ns = 0) {
    if (cloud.empty()) return;
    snapshot_ = processor_->process(cloud, pose);
    snapshot_stamp_ns_ = std::max(snapshot_stamp_ns_, stamp_ns + duration_ns);
    input.stamp_ns = stamp_ns;
    ++revision_;
    ++processed_count_;
    if (&input == &left_state_) ++left_processed_count_;
    processing_ms_ = std::chrono::duration<double, std::milli>(
      SteadyClock::now() - started).count();
  }

  // Use the exact transform or skip this observation. The listener runs on a
  // separate executor so it can receive the next odometry sample during a wait.
  template<class Work>
  void withScanTransforms(Work work) {
    try {
      work();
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

  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr message) {
    if (!beginScan(message->header.stamp, right_state_)) return;
    withScanTransforms([&]() {
      const rclcpp::Time stamp(message->header.stamp, get_clock()->get_clock_type());
      if (message->header.frame_id.empty()) throw std::invalid_argument("cloud frame_id is empty");
      validateCloud(*message);
      const auto timeout = rclcpp::Duration::from_seconds(tf_timeout_sec_);
      const auto map_from_sensor = toEigen(tf_buffer_->lookupTransform(
        target_frame_, sensor_frame_, stamp, timeout).transform);
      const auto map_from_cloud = message->header.frame_id == target_frame_
        ? Eigen::Isometry3d::Identity()
        : toEigen(tf_buffer_->lookupTransform(
            target_frame_, message->header.frame_id, stamp, timeout).transform);
      Cloud source;
      pcl::fromROSMsg(*message, source);
      if (left_input_) {
        const auto base_from_cloud = toEigen(tf_buffer_->lookupTransform(
          "base_link", message->header.frame_id, stamp, timeout).transform);
        const auto base_from_sensor = toEigen(tf_buffer_->lookupTransform(
          "base_link", sensor_frame_, stamp, timeout).transform);
        source.erase(std::remove_if(source.begin(), source.end(), [&](const pcl::PointXYZ & point) {
          const Eigen::Vector3d xyz = base_from_cloud * point.getVector3fMap().cast<double>();
          return !keepHalf(xyz, base_from_sensor.translation(), false);
        }), source.end());
      }
      // Registered points are already in odom/map. Undo the exact LiDAR pose,
      // including extrinsics and roll/pitch, before FreeDOM generates rays.
      const Eigen::Matrix4f sensor_from_cloud =
        (map_from_sensor.inverse() * map_from_cloud).matrix().cast<float>();
      Cloud sensor_cloud;
      pcl::transformPointCloud(source, sensor_cloud, sensor_from_cloud);
      integrate(sensor_cloud, map_from_sensor, stamp.nanoseconds(), right_state_, right_state_.last_attempt);
    });
  }

  void onLeftCloud(LivoxCloud::ConstSharedPtr message) {
    if (message->points.empty() || !beginScan(message->header.stamp, left_state_)) return;
    const rclcpp::Time start(message->header.stamp, get_clock()->get_clock_type());
    if (!pending_left_.empty() && start <= pending_left_.back().start) {
      ++stale_skips_;
      return;
    }
    const auto max_offset = std::max_element(message->points.begin(), message->points.end(),
      [](const auto & a, const auto & b) {return a.offset_time < b.offset_time;})->offset_time;
    const auto end = start + rclcpp::Duration::from_nanoseconds(max_offset);
    pending_left_.push_back({std::move(message), start, end, left_state_.last_attempt});
  }

  void processPendingLeft() {
    // Rate-limited scans enter the queue in order. Let
    // the TF listener fill the buffer while the executor handles other work.
    const auto started = SteadyClock::now();
    while (!pending_left_.empty() && started - pending_left_.front().received >= kLeftTfWait) {
      pending_left_.pop_front();
      ++left_tf_expired_;
      ++tf_skips_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "FreeDOM left scan TF wait expired");
    }
    if (pending_left_.empty()) return;
    const auto & front = pending_left_.front();
    if (!tf_buffer_->canTransform(target_frame_, "base_link", front.end) ||
        !tf_buffer_->canTransform(target_frame_, "base_link", front.start)) return;

    auto scan = std::move(pending_left_.front());
    pending_left_.pop_front();
    withScanTransforms([&]() {
      const auto duration_ns = (scan.end - scan.start).nanoseconds();
      const auto at_start = toEigen(tf_buffer_->lookupTransform(
        target_frame_, "base_link", scan.start).transform);
      const auto at_end = duration_ns == 0 ? at_start : toEigen(tf_buffer_->lookupTransform(
        target_frame_, "base_link", scan.end).transform);
      const Eigen::Quaterniond first_rotation(at_start.linear()), last_rotation(at_end.linear());
      const Eigen::Isometry3d map_from_left = at_end * base_from_left_;
      const Eigen::Isometry3d left_from_map = map_from_left.inverse();
      const double fraction_per_ns = duration_ns == 0 ? 0.0 : 1.0 / duration_ns;
      Cloud left;
      left.reserve(scan.message->points.size());
      for (const auto & point : scan.message->points) {
        const auto tag = point.tag & 0x30;
        if (tag != 0 && tag != 0x10) continue;
        const Eigen::Vector3d raw(point.x, point.y, point.z);
        if (raw.squaredNorm() < 0.09) continue;
        const Eigen::Vector3d base = base_from_left_ * raw;
        if (!keepHalf(base, base_from_left_.translation(), true)) continue;
        // Deskew endpoints to the end-of-scan LiDAR pose used for raycasting.
        const double fraction = point.offset_time * fraction_per_ns;
        const Eigen::Vector3d world = first_rotation.slerp(fraction, last_rotation) * base +
          at_start.translation() + fraction * (at_end.translation() - at_start.translation());
        const Eigen::Vector3f result = (left_from_map * world).cast<float>();
        left.push_back(pcl::PointXYZ(result.x(), result.y(), result.z()));
      }
      integrate(left, map_from_left, scan.start.nanoseconds(), left_state_, started, duration_ns);
    });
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
      "left_processed=%llu tf_skips=%llu stale_skips=%llu errors=%llu points=%zu revision=%llu "
      "process_ms=%.2f left_pending=%zu left_tf_expired=%llu",
      session_id_.c_str(), processor_ != nullptr, paused_, frozen_,
      static_cast<unsigned long long>(input_count_),
      static_cast<unsigned long long>(processed_count_),
      static_cast<unsigned long long>(left_processed_count_),
      static_cast<unsigned long long>(tf_skips_), static_cast<unsigned long long>(stale_skips_),
      static_cast<unsigned long long>(error_count_), snapshot_.size(),
      static_cast<unsigned long long>(revision_), processing_ms_, pending_left_.size(),
      static_cast<unsigned long long>(left_tf_expired_));
  }

  rclcpp::CallbackGroup::SharedPtr callbacks_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr input_;
  rclcpp::Subscription<LivoxCloud>::SharedPtr left_input_;
  std::deque<PendingLeftScan> pending_left_;
  Eigen::Isometry3d base_from_left_{Eigen::Isometry3d::Identity()};
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Service<Trigger>::SharedPtr start_, save_, cancel_;
  rclcpp::Service<SetBool>::SharedPtr pause_;
  rclcpp::Service<ClearTerrain>::SharedPtr clear_;
  rclcpp::TimerBase::SharedPtr snapshot_timer_, diagnostics_timer_, left_timer_;
  std::unique_ptr<map_processing::FreedomProcessor> processor_;
  Cloud snapshot_;
  std::unordered_set<std::string> used_sessions_;
  std::string session_id_, target_frame_, sensor_frame_, output_path_, snapshot_topic_, saved_metadata_;
  int64_t accept_after_ns_{0}, snapshot_stamp_ns_{0};
  InputState right_state_, left_state_;
  uint64_t revision_{0}, input_count_{0}, processed_count_{0}, tf_skips_{0}, stale_skips_{0}, error_count_{0};
  uint64_t left_processed_count_{0}, left_tf_expired_{0};
  double process_hz_{5.0}, tf_timeout_sec_{0.05}, processing_ms_{0.0};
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
