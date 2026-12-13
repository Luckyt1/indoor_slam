#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/empty.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/static_transform_broadcaster.h"

namespace
{
constexpr double kPi = 3.141592653589793;
constexpr std::size_t kBins = 720;
constexpr double kAngleStep = 2.0 * kPi / kBins;
constexpr double kMinRange = 0.18;
constexpr double kMaxRange = 12.0;
constexpr auto kNan = std::numeric_limits<float>::quiet_NaN();
const rclcpp::Duration kFresh = rclcpp::Duration::from_seconds(0.20);

using Cloud = livox_ros_driver2::msg::CustomMsg;
using Scan = sensor_msgs::msg::LaserScan;
using Imu = sensor_msgs::msg::Imu;

void add_range(
  std::vector<float> & bins, double x, double y, double range)
{
  if (range < kMinRange || range >= kMaxRange) {return;}
  const auto index = static_cast<std::size_t>(
    std::lround((std::atan2(y, x) + kPi) / kAngleStep)) % kBins;
  auto & bin = bins[index];
  bin = std::fmin(bin, static_cast<float>(range));
}

Scan make_scan(const builtin_interfaces::msg::Time & time, const std::string & frame)
{
  Scan scan;
  scan.header.stamp = time;
  scan.header.frame_id = frame;
  scan.angle_min = -kPi;
  scan.angle_max = -kPi + (kBins - 1) * kAngleStep;
  scan.angle_increment = kAngleStep;
  scan.range_min = kMinRange;
  scan.range_max = kMaxRange;
  scan.ranges.assign(kBins, kNan);
  return scan;
}

class DualLivoxScan : public rclcpp::Node
{
public:
  DualLivoxScan()
  : Node("dual_livox_scan"), static_tf_(this)
  {
    const auto base = declare_parameter<std::string>("base_frame", "base_link");
    if (base.empty()) {throw std::invalid_argument("base_frame must be set");}
    merged_ = create_publisher<Scan>("/scan_merged", 1);
    health_ = create_publisher<std_msgs::msg::Empty>("/livox/health", rclcpp::SensorDataQoS());
    imu_ = create_subscription<Imu>(
      "/livox/imu", rclcpp::SensorDataQoS(), [this](const Imu & msg) {
        last_imu_ = rclcpp::Time(msg.header.stamp, get_clock()->get_clock_type());
      });
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    const std::array<std::string, 2> names{"right", "left"};
    for (std::size_t i = 0; i < names.size(); ++i) {
      const auto & side = names[i];
      auto & sensor = sensors_[i];
      const auto xyz = declare_parameter(side + ".xyz", std::vector<double>{});
      const auto rpy = declare_parameter(side + ".rpy", std::vector<double>{});
      auto & box = sensor.self_filter_box;
      box = declare_parameter(side + ".self_filter_box", std::vector<double>{});
      if (xyz.size() != 3 || rpy.size() != 3 ||
        !std::all_of(xyz.begin(), xyz.end(), [](double v) {return std::isfinite(v);}) ||
        !std::all_of(rpy.begin(), rpy.end(), [](double v) {return std::isfinite(v);}))
      {
        throw std::invalid_argument("missing Livox calibration for " + side);
      }
      if (!box.empty() &&
        ((box.size() != 4 && box.size() != 6) ||
        !std::all_of(box.begin(), box.end(), [](double v) {return std::isfinite(v);}) ||
        box[0] >= box[1] || box[2] >= box[3] || (box.size() == 6 && box[4] >= box[5])))
      {
        throw std::invalid_argument("invalid Livox self_filter_box for " + side);
      }
      sensor.origin = tf2::Vector3(xyz[0], xyz[1], xyz[2]);
      tf2::Quaternion mount;
      mount.setRPY(rpy[0], rpy[1], rpy[2]);
      sensor.level = tf2::Matrix3x3(mount);
      sensor.frame = "livox_" + side + "_level";
      sensor.scan = create_publisher<Scan>("/scan_" + side, 1);
      sensor.cloud = create_subscription<Cloud>(
        i == 0 ? "/livox/lidar" : "/livox/lidar_left", rclcpp::SensorDataQoS(),
        [this, i](const Cloud & msg) {project(i, msg);});
      geometry_msgs::msg::TransformStamped transform;
      transform.header.frame_id = base;
      transform.header.stamp = now();
      transform.child_frame_id = sensor.frame;
      transform.transform.translation.x = xyz[0];
      transform.transform.translation.y = xyz[1];
      transform.transform.translation.z = xyz[2];
      transform.transform.rotation.w = 1.0;
      transforms.push_back(transform);
    }
    base_ = base;
    static_tf_.sendTransform(transforms);
  }

private:
  struct Sensor
  {
    std::string frame;
    tf2::Vector3 origin;
    tf2::Matrix3x3 level;
    std::vector<double> self_filter_box;
    Scan preview;
    bool fresh_preview{false};
    rclcpp::Publisher<Scan>::SharedPtr scan;
    rclcpp::Subscription<Cloud>::SharedPtr cloud;
  };

  void project(std::size_t index, const Cloud & msg)
  {
    auto & sensor = sensors_[index];
    const auto clock = get_clock()->get_clock_type();
    const rclcpp::Time stamp(msg.header.stamp, clock);
    const auto received_at = now();
    if (stamp > received_at || received_at - stamp > kFresh || msg.points.empty()) {return;}
    if (index == 0 && last_imu_.nanoseconds() != 0 &&
      last_imu_ <= received_at && received_at - last_imu_ <= kFresh)
    {
      health_->publish(std_msgs::msg::Empty());
    }
    Scan scan = make_scan(msg.header.stamp, sensor.frame);
    Scan preview = make_scan(msg.header.stamp, base_);
    bool valid = false;
    const auto & box = sensor.self_filter_box;
    const bool xy_body_mask = box.size() == 4;
    for (const auto & point : msg.points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const auto level = sensor.level * tf2::Vector3(point.x, point.y, point.z);
      const auto base = level + sensor.origin;
      // A configured XY body mask replaces the default chassis rectangle.
      // A six-value box remains an additional mask for a particular height band.
      if (base.z() < 0.05 || base.z() > 1.0 ||
        (!xy_body_mask && std::abs(base.x()) < 0.40 && std::abs(base.y()) < 0.19))
      {
        continue;
      }
      // Suppress the per-sensor chassis returns before selecting the nearest ray.
      if (!box.empty() &&
        base.x() >= box[0] && base.x() <= box[1] &&
        base.y() >= box[2] && base.y() <= box[3] &&
        (xy_body_mask || (base.z() >= box[4] && base.z() <= box[5])))
      {
        continue;
      }
      const auto range = std::hypot(level.x(), level.y());
      if (range < kMinRange || range >= kMaxRange) {continue;}
      valid = true;
      add_range(scan.ranges, level.x(), level.y(), range);
      add_range(preview.ranges, base.x(), base.y(), std::hypot(base.x(), base.y()));
    }
    sensor.fresh_preview = valid;
    if (!valid) {return;}
    sensor.scan->publish(scan);
    sensor.preview = std::move(preview);
    if (index != 0) {return;}
    const auto & other = sensors_[1 - index];
    const rclcpp::Time other_stamp(other.preview.header.stamp, clock);
    if (!other.fresh_preview || received_at - other_stamp > kFresh) {return;}
    Scan merged = sensor.preview;
    if (other_stamp > stamp) {merged.header.stamp = other.preview.header.stamp;}
    for (std::size_t i = 0; i < merged.ranges.size(); ++i) {
      merged.ranges[i] = std::fmin(merged.ranges[i], other.preview.ranges[i]);
    }
    merged_->publish(merged);
  }

  std::string base_;
  std::array<Sensor, 2> sensors_;
  tf2_ros::StaticTransformBroadcaster static_tf_;
  rclcpp::Time last_imu_{0, 0, RCL_ROS_TIME};
  rclcpp::Publisher<Scan>::SharedPtr merged_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr health_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DualLivoxScan>());
  rclcpp::shutdown();
}
