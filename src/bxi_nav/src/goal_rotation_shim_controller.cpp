#include <cmath>
#include <optional>
#include <stdexcept>

#include "nav_2d_utils/tf_help.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "obstacle_signal.hpp"

namespace bxi_nav
{

class GoalRotationShimController
  : public nav2_rotation_shim_controller::RotationShimController
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
  {
    const auto node = parent.lock();
    nav2_util::declare_parameter_if_not_declared(
      node, name + ".max_rotation_time", rclcpp::ParameterValue(20.0));
    node->get_parameter(name + ".max_rotation_time", max_rotation_time_);
    if (!std::isfinite(max_rotation_time_) || max_rotation_time_ <= 0.0) {
      throw std::invalid_argument(name + ".max_rotation_time must be finite and positive");
    }
    RotationShimController::configure(parent, name, tf, costmap_ros);
    obstacle_.subscribe(*node);
    resetRotationTimer();
    RCLCPP_INFO(
      logger_, "Endpoint stopping uses the Nav2 goal checker in frame '%s'",
      costmap_ros_->getGlobalFrameID().c_str());
  }

  void activate() override
  {
    RotationShimController::activate();
    resetRotationTimer();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    if (path.poses.empty()) {
      throw nav2_core::PlannerException("Cannot follow an empty path");
    }
    RotationShimController::setPlan(path);
    // Match ControllerServer::setPlannerPath. The base path sampler can rewrite
    // a sampled point's timestamp, so keep the original endpoint separately.
    goal_pose_ = path.poses.back();
    goal_pose_.header.frame_id = path.header.frame_id;
    resetRotationTimer();
  }

  void cleanup() override
  {
    obstacle_.reset();
    resetRotationTimer();
    RotationShimController::cleanup();
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override
  {
    if (!rotation_timeout_error_.empty()) {
      throw nav2_core::PlannerException(rotation_timeout_error_);
    }
    const auto obstacle = obstacle_.snapshot();
    if (rotation_started_at_ && !obstacle.blocked) {
      // TF/collision failure at the deadline must not hand off and renew the budget.
      checkRotationTime(last_heading_error_);
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      // Check TF freshness at the controller's current time, not delayed odometry
      // time. Keep the original endpoint stamp for the formal goal checker below.
      auto current_goal = goal_pose_;
      current_goal.header.stamp = clock_->now();
      geometry_msgs::msg::PoseStamped transformed_goal;
      auto tolerance = rclcpp::Duration::from_seconds(costmap_ros_->getTransformTolerance());
      if (!nav_2d_utils::transformPose(
          tf_, pose.header.frame_id, current_goal, transformed_goal, tolerance))
      {
        // Humble can tolerate PlannerException and still run an unchecked goal
        // TF lookup. Abort before that lookup can mistake a default pose for arrival.
        throw std::runtime_error("Navigation goal TF is unavailable or stale; stopping navigation");
      }
    }
    if (obstacle.blocked) {
      resetRotationTimer();
      geometry_msgs::msg::TwistStamped stop;
      stop.header = pose.header;
      last_angular_vel_ = 0.0;
      return stop;
    }
    bool skip_path_heading = false;
    if (rotate_to_goal_heading_) {
      std::lock_guard<std::mutex> lock(mutex_);
      std::optional<geometry_msgs::msg::TwistStamped> rotation_command;
      double angular_distance = 0.0;
      try {
        geometry_msgs::msg::PoseStamped goal;
        auto transform_tolerance = rclcpp::Duration::from_seconds(
          costmap_ros_->getTransformTolerance());
        // Use the same frame, endpoint timestamp and TF fallback as
        // ControllerServer::isGoalReached. Body-frame XY mixes height into
        // distance when the robot tilts and can accept the goal too early.
        if (!nav_2d_utils::transformPose(
            costmap_ros_->getTfBuffer(), costmap_ros_->getGlobalFrameID(),
            goal_pose_, goal, transform_tolerance))
        {
          throw nav2_core::PlannerException("Unable to transform the goal to the costmap frame");
        }
        angular_distance = angles::shortest_angular_distance(
          tf2::getYaw(pose.pose.orientation), tf2::getYaw(goal.pose.orientation));
        // Share the formal checker's stateful XY latch instead of independently
        // declaring arrival from the rotation shim's position/yaw tolerances.
        if (goal_checker->isGoalReached(pose.pose, goal.pose, velocity)) {
          RCLCPP_INFO_THROTTLE(
            logger_, *clock_, 2000,
            "Nav2 goal checker accepted endpoint: frame=%s xy_error=%.3f m yaw_error=%.3f rad",
            goal.header.frame_id.c_str(),
            std::hypot(
              goal.pose.position.x - pose.pose.position.x,
              goal.pose.position.y - pose.pose.position.y),
            angular_distance);
          geometry_msgs::msg::TwistStamped stop;
          stop.header = pose.header;
          last_angular_vel_ = 0.0;
          return stop;
        }
        geometry_msgs::msg::Pose pose_tolerance;
        geometry_msgs::msg::Twist velocity_tolerance;
        if (!goal_checker->getTolerances(pose_tolerance, velocity_tolerance)) {
          throw nav2_core::PlannerException("Goal checker does not provide rotation tolerances");
        }
        position_goal_checker_->setXYGoalTolerance(pose_tolerance.position.x);

        if (position_goal_checker_->isGoalReached(
            pose.pose, goal.pose, velocity))
        {
          // Once near the endpoint, only align its final yaw. If the formal
          // checker still rejects an aligned pose, let the primary controller
          // satisfy its remaining conditions instead of stopping prematurely.
          skip_path_heading = true;
          const double yaw_tolerance = std::abs(tf2::getYaw(pose_tolerance.orientation));
          if (std::abs(angular_distance) >= yaw_tolerance) {
            rotation_command = computeRotateToHeadingCommand(angular_distance, pose, velocity);
          }
        }
      } catch (const std::runtime_error & error) {
        skip_path_heading = true;
        RCLCPP_INFO_THROTTLE(
          logger_, *clock_, 2000,
          "Unable to check the goal in the costmap frame; using primary controller: %s",
          error.what());
      }
      if (rotation_command) {
        checkRotationTime(angular_distance);
        last_angular_vel_ = rotation_command->twist.angular.z;
        return *rotation_command;
      }
    }

    if (path_updated_ && !skip_path_heading) {
      auto * costmap = costmap_ros_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(
        *(costmap->getMutex()));
      std::lock_guard<std::mutex> lock(mutex_);
      std::optional<geometry_msgs::msg::TwistStamped> rotation_command;
      double angular_distance = 0.0;
      try {
        const auto sampled_point = transformLatestToBase(getSampledPathPt());
        angular_distance = std::atan2(
          sampled_point.position.y, sampled_point.position.x);
        const double angular_threshold =
          in_rotation_ ? angular_disengage_threshold_ : angular_dist_threshold_;

        if (std::abs(angular_distance) > angular_threshold) {
          in_rotation_ = true;
          rotation_command = computeRotateToHeadingCommand(angular_distance, pose, velocity);
        }
      } catch (const std::runtime_error & error) {
        RCLCPP_DEBUG(
          logger_, "Unable to rotate to the path heading using the latest TF: %s",
          error.what());
      }
      if (rotation_command) {
        checkRotationTime(angular_distance);
        last_angular_vel_ = rotation_command->twist.angular.z;
        return *rotation_command;
      }
      path_updated_ = false;
    }

    in_rotation_ = false;
    auto command = primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
    resetRotationTimer();
    last_angular_vel_ = command.twist.angular.z;
    return command;
  }

private:
  ObstacleSignal obstacle_;
  geometry_msgs::msg::PoseStamped goal_pose_;
  double max_rotation_time_{20.0};
  double last_heading_error_{0.0};
  std::optional<rclcpp::Time> rotation_started_at_;
  std::string rotation_timeout_error_;

  void resetRotationTimer()
  {
    rotation_started_at_.reset();
    rotation_timeout_error_.clear();
  }

  void checkRotationTime(double angular_distance)
  {
    last_heading_error_ = angular_distance;
    const auto now = clock_->now();
    if (!rotation_started_at_ || now < *rotation_started_at_) {
      rotation_started_at_ = now;
    }
    const double elapsed = (now - *rotation_started_at_).seconds();
    if (elapsed < max_rotation_time_) {
      return;
    }
    rotation_timeout_error_ =
      "Rotation shim exceeded max_rotation_time=" + std::to_string(max_rotation_time_) +
      " s: elapsed=" + std::to_string(elapsed) +
      " s, last heading error=" + std::to_string(last_heading_error_) + " rad";
    RCLCPP_ERROR(logger_, "%s", rotation_timeout_error_.c_str());
    // Keep this outside the TF/collision fallback catches: a timed-out rotation
    // must stop FollowPath, even if the next sample would fail over to MPPI.
    throw nav2_core::PlannerException(rotation_timeout_error_);
  }

  geometry_msgs::msg::Pose transformLatestToBase(geometry_msgs::msg::PoseStamped point)
  {
    point.header.stamp = rclcpp::Time(0);
    return transformPoseToBaseFrame(point);
  }
};

}  // namespace bxi_nav

PLUGINLIB_EXPORT_CLASS(bxi_nav::GoalRotationShimController, nav2_core::Controller)
