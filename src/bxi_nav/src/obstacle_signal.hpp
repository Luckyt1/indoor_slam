#pragma once

#include <algorithm>
#include <cstdint>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace bxi_nav
{

enum ObstacleState : uint8_t {CLEAR = 0, BLOCKED = 1, UNAVAILABLE = 2};

class ObstacleSignal
{
public:
  struct Snapshot
  {
    bool blocked;
    bool fresh;
    int64_t blocked_time_ns;
    bool unavailable;
  };

  template<typename NodeT>
  void subscribe(NodeT & node)
  {
    clock_ = node.get_clock();
    subscription_ = node.template create_subscription<std_msgs::msg::UInt8>(
      "/nav/obstacle_state", rclcpp::QoS(1),
      [this](std_msgs::msg::UInt8::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!clock_) {return;}
        const auto now = clock_->now().nanoseconds();
        accountUntil(now);
        blocked_ = msg->data != CLEAR;
        unavailable_ = msg->data != CLEAR && msg->data != BLOCKED;
        received_ = true;
        updated_at_ns_ = now;
      });
  }

  void reset()
  {
    subscription_.reset();
    std::lock_guard<std::mutex> lock(mutex_);
    clock_.reset();
    received_ = false;
    blocked_ = false;
    unavailable_ = false;
    blocked_time_ns_ = 0;
    accounted_at_ns_ = 0;
    updated_at_ns_ = 0;
  }

  Snapshot snapshot()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!clock_) {return {false, false, 0, false};}
    const auto now = clock_->now().nanoseconds();
    accountUntil(now);
    return {blocked_, received_ && now >= updated_at_ns_ &&
      now - updated_at_ns_ < kValidityNs, blocked_time_ns_, unavailable_};
  }

private:
  void accountUntil(int64_t now)
  {
    if (now < accounted_at_ns_) {received_ = false;}
    if (received_ && blocked_ && !unavailable_) {
      const auto until = std::min(now, updated_at_ns_ + kValidityNs);
      if (until > accounted_at_ns_) {
        blocked_time_ns_ += until - accounted_at_ns_;
      }
    }
    accounted_at_ns_ = now;
  }

  static constexpr int64_t kValidityNs = 500'000'000;
  std::mutex mutex_;
  rclcpp::Clock::SharedPtr clock_;
  bool received_{false};
  // Expiry ends the timeout exemption, but only an explicit clear permits motion.
  bool blocked_{false};
  bool unavailable_{false};
  int64_t blocked_time_ns_{0};
  int64_t accounted_at_ns_{0};
  int64_t updated_at_ns_{0};
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr subscription_;
};

}  // namespace bxi_nav
