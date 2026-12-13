#include "nav2_controller/plugins/pose_progress_checker.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "obstacle_signal.hpp"

namespace bxi_nav
{

class ObstacleProgressChecker : public nav2_controller::PoseProgressChecker
{
public:
  void initialize(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    const std::string & name) override
  {
    PoseProgressChecker::initialize(parent, name);
    obstacle_.subscribe(*parent.lock());
  }

  bool check(geometry_msgs::msg::PoseStamped & pose) override
  {
    const auto obstacle = obstacle_.snapshot();
    if (baseline_pose_set_) {
      baseline_time_ = baseline_time_ + rclcpp::Duration::from_nanoseconds(
        obstacle.blocked_time_ns - accounted_wait_ns_);
    }
    accounted_wait_ns_ = obstacle.blocked_time_ns;
    return (obstacle.blocked && obstacle.fresh && !obstacle.unavailable) ||
           PoseProgressChecker::check(pose);
  }

  void reset() override
  {
    PoseProgressChecker::reset();
    accounted_wait_ns_ = obstacle_.snapshot().blocked_time_ns;
  }

private:
  ObstacleSignal obstacle_;
  int64_t accounted_wait_ns_{0};
};

}  // namespace bxi_nav

PLUGINLIB_EXPORT_CLASS(bxi_nav::ObstacleProgressChecker, nav2_core::ProgressChecker)
