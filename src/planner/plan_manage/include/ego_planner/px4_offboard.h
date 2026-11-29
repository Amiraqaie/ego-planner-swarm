#ifndef EGO_PLANNER_PX4_OFFBOARD_H
#define EGO_PLANNER_PX4_OFFBOARD_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cmath>
#include <functional>
#include <mutex>
#include <thread>
#include <stdexcept>
#include <string>
#include <utility>

#include <px4_msgs/msg/vehicle_status.hpp>
#include <rclcpp/rclcpp.hpp>

namespace ego_planner
{
class Px4Offboard
{
public:
  ~Px4Offboard() { stop(); }

  void stop()
  {
    // spin_once has a bounded wait, even if the ROS context is already down.
    running_ = false;
    if (status_thread_.joinable())
      status_thread_.join();
    status_executor_.reset();
    status_sub_.reset();
    status_group_.reset();
  }

  void init(rclcpp::Node &node, std::function<void()> on_exit)
  {
    enabled_ = node.declare_parameter("px4/require_offboard", false);
    const auto topic = node.declare_parameter<std::string>("px4/vehicle_status_topic", "/fmu/out/vehicle_status");
    const auto timeout = node.declare_parameter("px4/vehicle_status_timeout", 1.0);
    if (!enabled_)
      return;

    if (!(timeout > 0.0) || !std::isfinite(timeout))
      throw std::invalid_argument("px4/vehicle_status_timeout must be finite and positive");

    logger_ = node.get_logger();
    status_topic_ = topic;
    timeout_ = std::chrono::duration<double>(timeout);
    on_exit_ = std::move(on_exit);
    // Keep the status callback off the executor that owns the goal and trajectory.
    status_group_ = node.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    rclcpp::SubscriptionOptions subscription_options;
    subscription_options.callback_group = status_group_;
    status_sub_ = node.create_subscription<px4_msgs::msg::VehicleStatus>(
        topic, rclcpp::SensorDataQoS(),
        [this](px4_msgs::msg::VehicleStatus::ConstSharedPtr status)
        {
          std::lock_guard<std::mutex> lock(status_mutex_);
          const auto now = std::chrono::steady_clock::now();
          checkTimeout(now, status.get());
          last_status_ = now;
          const bool offboard = status->nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
          if (offboard && !offboard_)
            entered_at_ = rclcpp::Clock().now();
          if (!offboard && offboard_)
          {
            RCLCPP_WARN(logger_,
                "Offboard lost: reason=px4_mode_changed topic=%s nav_state=%u arming_state=%u failsafe=%d",
                status_topic_.c_str(), static_cast<unsigned>(status->nav_state),
                static_cast<unsigned>(status->arming_state), status->failsafe);
            latchLoss();
          }
          offboard_ = offboard;
        }, subscription_options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = node.get_node_base_interface()->get_context();
    status_executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    status_executor_->add_callback_group(status_group_, node.get_node_base_interface());
    running_ = true;
    status_thread_ = std::thread([this, context = executor_options.context] {
      // A bounded wait also handles destruction before the thread first enters spin.
      while (running_ && rclcpp::ok(context))
        status_executor_->spin_once(std::chrono::milliseconds(50));
    });
  }

  // Only the owning executor may consume the latch and cancel a goal.
  bool poll()
  {
    if (!enabled_)
      return false;
    bool lost;
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      checkTimeout(std::chrono::steady_clock::now(), nullptr);
      lost = std::exchange(loss_pending_, false);
    }
    if (lost)
      on_exit_();
    return lost;
  }

  bool ready() const
  {
    if (!enabled_)
      return true;
    std::lock_guard<std::mutex> lock(status_mutex_);
    return offboard_ && !loss_pending_ && std::chrono::steady_clock::now() - last_status_ < timeout_;
  }

  bool enabled() const { return enabled_; }

  std::uint64_t generation() const
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return generation_;
  }

  template <typename Publish>
  bool publishIfCurrent(std::uint64_t generation, bool require_ready, Publish publish)
  {
    if (enabled_)
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      checkTimeout(std::chrono::steady_clock::now(), nullptr);
      if (generation != generation_ || loss_pending_ || (require_ready && !offboard_))
        return false;
      publish();
    }
    else
      publish();
    return true;
  }

  rclcpp::Time executionStart(const rclcpp::Time &planned_start) const
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    return enabled_ && planned_start < entered_at_ ? entered_at_ : planned_start;
  }

private:
  void checkTimeout(std::chrono::steady_clock::time_point now,
                    const px4_msgs::msg::VehicleStatus *arriving_status)
  {
    if (!offboard_ || now - last_status_ < timeout_)
      return;

    const double age = std::chrono::duration<double>(now - last_status_).count();
    const int arriving_nav_state = arriving_status ? arriving_status->nav_state : -1;
    RCLCPP_WARN(logger_,
        "Offboard lost: reason=vehicle_status_timeout topic=%s callback_gap=%.3fs limit=%.3fs "
        "detected_by=%s arriving_nav_state=%d",
        status_topic_.c_str(), age, timeout_.count(),
        arriving_status ? "late_status_callback" : "poll", arriving_nav_state);
    latchLoss();
  }

  void latchLoss()
  {
    offboard_ = false;
    loss_pending_ = true;
    ++generation_;
  }

  rclcpp::Logger logger_ = rclcpp::get_logger("px4_offboard");
  std::string status_topic_;
  bool enabled_ = false;
  mutable std::mutex status_mutex_;
  bool offboard_ = false;
  bool loss_pending_ = false;
  std::uint64_t generation_ = 0;
  std::chrono::steady_clock::time_point last_status_;
  std::chrono::duration<double> timeout_{1.0};
  rclcpp::Time entered_at_{0, 0, RCL_SYSTEM_TIME};
  std::function<void()> on_exit_;
  rclcpp::CallbackGroup::SharedPtr status_group_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr status_sub_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> status_executor_;
  std::atomic<bool> running_{false};
  std::thread status_thread_;
};
}  // namespace ego_planner

#endif
