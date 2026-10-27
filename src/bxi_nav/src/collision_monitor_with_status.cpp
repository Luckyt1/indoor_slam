#include <cmath>
#include <stdexcept>

#include "bxi_nav_interfaces/msg/nav_status.hpp"
#include "nav2_collision_monitor/collision_monitor_node.hpp"
#include "obstacle_signal.hpp"

namespace bxi_nav
{

// Humble's Scan silently returns no points on sensor/TF loss, which looks clear.
class CheckedScan : public nav2_collision_monitor::Scan
{
public:
  using nav2_collision_monitor::Scan::Scan;

  void getData(
    const rclcpp::Time & time, std::vector<nav2_collision_monitor::Point> & points) const override
  {
    if (!data_ || !sourceValid(data_->header.stamp, time) ||
      rclcpp::Time(data_->header.stamp) > time || data_->ranges.empty() ||
      !std::isfinite(data_->angle_min) || !std::isfinite(data_->angle_increment) ||
      !std::isfinite(data_->range_min) || !std::isfinite(data_->range_max) ||
      data_->range_min < 0.0 || data_->range_max <= data_->range_min)
    {
      throw std::runtime_error("Missing, stale or invalid laser scan");
    }
    tf2::Transform transform;
    const bool transformed = base_shift_correction_ ?
      nav2_util::getTransform(
      data_->header.frame_id, data_->header.stamp, base_frame_id_, time,
      global_frame_id_, transform_tolerance_, tf_buffer_, transform) :
      nav2_util::getTransform(
      data_->header.frame_id, base_frame_id_, transform_tolerance_, tf_buffer_, transform);
    if (!transformed) {
      throw std::runtime_error("Laser scan transform unavailable");
    }
    bool usable = false;
    double angle = data_->angle_min;
    for (const auto range : data_->ranges) {
      if (std::isfinite(range) && range >= data_->range_min && range <= data_->range_max) {
        const auto point = transform * tf2::Vector3(range * std::cos(angle), range * std::sin(angle), 0.0);
        points.push_back({point.x(), point.y()});
        usable = true;
      } else if (std::isinf(range) && range > 0.0) {
        usable = true;  // LaserScan +inf is a valid no-return measurement.
      }
      angle += data_->angle_increment;
    }
    if (!usable) {
      throw std::runtime_error("Laser scan has no usable measurements");
    }
  }
};

class CollisionMonitorWithStatus : public nav2_collision_monitor::CollisionMonitor
{
public:
  using nav2_collision_monitor::CollisionMonitor::CollisionMonitor;

protected:
  nav2_util::CallbackReturn on_configure(const rclcpp_lifecycle::State & state) override
  {
    const auto result = CollisionMonitor::on_configure(state);
    if (result != nav2_util::CallbackReturn::SUCCESS) {
      return result;
    }
    sources_.clear();
    try {
      // Copy the array before the temporary Parameter is destroyed.
      const auto source_names = get_parameter("observation_sources").as_string_array();
      for (const auto & name : source_names) {
        if (get_parameter(name + ".type").as_string() != "scan") {
          throw std::runtime_error("Obstacle status requires scan observation sources");
        }
        auto source = std::make_shared<CheckedScan>(
          shared_from_this(), name, tf_buffer_, get_parameter("base_frame_id").as_string(),
          get_parameter("odom_frame_id").as_string(),
          tf2::durationFromSec(get_parameter("transform_tolerance").as_double()),
          rclcpp::Duration::from_seconds(get_parameter("source_timeout").as_double()),
          get_parameter("base_shift_correction").as_bool());
        source->configure();
        sources_.push_back(source);
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "%s", error.what());
      CollisionMonitor::on_cleanup(state);
      return nav2_util::CallbackReturn::FAILURE;
    }
    obstacle_pub_ = create_publisher<std_msgs::msg::UInt8>("/nav/obstacle_state", 1);
    nav_status_sub_ = create_subscription<bxi_nav_interfaces::msg::NavStatus>(
      "/nav/status", rclcpp::QoS(1).reliable().transient_local(),
      [this](bxi_nav_interfaces::msg::NavStatus::ConstSharedPtr msg) {
        // Terminal status is published only once the gateway has released the old goal.
        if (msg->state == "pursuing" || msg->state == "navigating" ||
          msg->state == "succeeded" || msg->state == "failed" || msg->state == "canceled")
        {
          navigation_stop_ = false;
        } else if (msg->state == "blocked" || msg->state == "paused") {
          navigation_stop_ = true;
          if (process_active_) {cmd_vel_out_pub_->publish(geometry_msgs::msg::Twist());}
        }
      });
    cmd_vel_in_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      get_parameter("cmd_vel_in_topic").as_string(), 1,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        if (!process_active_ || !nav2_util::validateTwist(*msg)) {
          return;
        }
        try {
          if (std::none_of(sources_.begin(), sources_.end(),
            [](const auto & source) {return source->getEnabled();}))
          {
            throw std::runtime_error("No enabled obstacle observation source");
          }
          const auto input = navigation_stop_ ? std::make_shared<geometry_msgs::msg::Twist>() : msg;
          cmdVelInCallback(input);
          using namespace nav2_collision_monitor;
          const Velocity requested{msg->linear.x, msg->linear.y, msg->angular.z};
          if (!requested.isZero()) {
            last_requested_ = requested;
          }
          auto action = robot_action_prev_;
          // During a stop the controller sends zero; still test the approach
          // polygon with its last motion so zero input cannot fake clearance.
          if ((requested.isZero() || navigation_stop_) && !last_requested_.isZero() &&
            action.action_type != STOP)
          {
            std::vector<Point> points;
            for (const auto & source : sources_) {
              if (source->getEnabled()) {
                source->getData(now(), points);
              }
            }
            action = {DO_NOTHING, last_requested_};
            for (const auto & polygon : polygons_) {
              if (polygon->getEnabled() && polygon->getActionType() == APPROACH) {
                processApproach(polygon, points, last_requested_, action);
              }
            }
          }
          std_msgs::msg::UInt8 obstacle;
          obstacle.data = (action.action_type == STOP ||
            (action.action_type == APPROACH && action.req_vel.isZero())) ? BLOCKED : CLEAR;
          obstacle_pub_->publish(obstacle);
        } catch (const std::exception & error) {
          cmd_vel_out_pub_->publish(geometry_msgs::msg::Twist());
          std_msgs::msg::UInt8 obstacle;
          obstacle.data = UNAVAILABLE;
          obstacle_pub_->publish(obstacle);
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 2000, "Obstacle monitor stopped: %s", error.what());
        }
      });
    return result;
  }

  nav2_util::CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {
    obstacle_pub_->on_activate();
    last_requested_ = {0.0, 0.0, 0.0};
    return CollisionMonitor::on_activate(state);
  }

  nav2_util::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    obstacle_pub_->on_deactivate();
    return CollisionMonitor::on_deactivate(state);
  }

  nav2_util::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & state) override
  {
    obstacle_pub_.reset();
    nav_status_sub_.reset();
    return CollisionMonitor::on_cleanup(state);
  }

private:
  nav2_collision_monitor::Velocity last_requested_{0.0, 0.0, 0.0};
  bool navigation_stop_{false};
  rclcpp_lifecycle::LifecyclePublisher<std_msgs::msg::UInt8>::SharedPtr obstacle_pub_;
  rclcpp::Subscription<bxi_nav_interfaces::msg::NavStatus>::SharedPtr nav_status_sub_;
};

}  // namespace bxi_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<bxi_nav::CollisionMonitorWithStatus>();
  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
