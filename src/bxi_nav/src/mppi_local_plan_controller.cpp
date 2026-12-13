#include <algorithm>
#include <chrono>
#include <exception>
#include <mutex>

#include "nav2_mppi_controller/controller.hpp"
#include "nav_msgs/msg/path.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/time.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace bxi_nav
{

class MppiLocalPlanController : public nav2_mppi_controller::MPPIController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    MPPIController::configure(parent, name, tf, costmap_ros);
    local_plan_ = parent.lock()->create_publisher<nav_msgs::msg::Path>(
      "/debug/local_plan", rclcpp::QoS(1));
  }

  void activate() override
  {
    MPPIController::activate();
    local_plan_->on_activate();
    last_publish_ = {};
  }

  void deactivate() override
  {
    local_plan_->on_deactivate();
    MPPIController::deactivate();
  }

  void cleanup() override
  {
    local_plan_.reset();
    MPPIController::cleanup();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    auto command = MPPIController::computeVelocityCommands(pose, velocity, goal_checker);
    // Humble smooths the control sequence after constraining its velocities.
    const double vx_max = parent_.lock()->get_parameter(name_ + ".vx_max").as_double();
    command.twist.linear.x = std::min(command.twist.linear.x, vx_max);

    const auto now = std::chrono::steady_clock::now();
    if (now - last_publish_ >= std::chrono::milliseconds(200) &&
      local_plan_->is_activated() && local_plan_->get_subscription_count() > 0)
    {
      last_publish_ = now;
      try {
        publishLocalPlan(pose);
      } catch (const std::exception & error) {
        RCLCPP_DEBUG_THROTTLE(
          logger_, *clock_, 2000, "Local path display unavailable: %s", error.what());
      }
    }
    return command;
  }

private:
  void publishLocalPlan(const geometry_msgs::msg::PoseStamped & pose)
  {
    const auto to_map = tf_buffer_->lookupTransform("map", pose.header.frame_id, tf2::TimePointZero);
    auto trajectory = [this]() {
        std::lock_guard<std::mutex> lock(*parameters_handler_->getLock());
        return optimizer_.getOptimizedTrajectory();
      }();

    nav_msgs::msg::Path path;
    path.header.stamp = pose.header.stamp;
    path.header.frame_id = "map";
    path.poses.reserve(trajectory.shape()[0]);
    geometry_msgs::msg::PoseStamped point;
    for (size_t i = 0; i < trajectory.shape()[0]; ++i) {
      point.pose.position.x = trajectory(i, 0);
      point.pose.position.y = trajectory(i, 1);
      tf2::Quaternion heading;
      heading.setRPY(0.0, 0.0, trajectory(i, 2));
      point.pose.orientation = tf2::toMsg(heading);
      auto & mapped = path.poses.emplace_back();
      tf2::doTransform(point, mapped, to_map);
      mapped.header = path.header;
    }
    local_plan_->publish(path);
  }

  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr local_plan_;
  std::chrono::steady_clock::time_point last_publish_{};
};

}  // namespace bxi_nav

PLUGINLIB_EXPORT_CLASS(bxi_nav::MppiLocalPlanController, nav2_core::Controller)
