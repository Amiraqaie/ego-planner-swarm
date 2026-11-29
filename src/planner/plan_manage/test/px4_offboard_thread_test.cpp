#include "ego_planner/px4_offboard.h"

#include <iostream>

using namespace std::chrono_literals;

namespace
{
void require(bool condition, const char *message)
{
  if (!condition)
    throw std::runtime_error(message);
}

struct StatusPublisher
{
  explicit StatusPublisher(rclcpp::Node &node)
      : publisher(node.create_publisher<px4_msgs::msg::VehicleStatus>(
          "/test/vehicle_status", rclcpp::SensorDataQoS())),
        thread([this] {
          while (running)
          {
            px4_msgs::msg::VehicleStatus status;
            status.nav_state = mode;
            publisher->publish(status);
            std::this_thread::sleep_for(20ms);
          }
        })
  {
  }

  ~StatusPublisher() { stop(); }

  void stop()
  {
    running = false;
    if (thread.joinable())
      thread.join();
  }

  rclcpp::Publisher<px4_msgs::msg::VehicleStatus>::SharedPtr publisher;
  std::atomic<bool> running{true};
  std::atomic<std::uint8_t> mode{px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD};
  std::thread thread;
};
}  // namespace

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  int result = 0;
  try
  {
    const auto options = rclcpp::NodeOptions()
        .append_parameter_override("px4/require_offboard", true)
        .append_parameter_override("px4/vehicle_status_topic", "/test/vehicle_status")
        .append_parameter_override("px4/vehicle_status_timeout", 3.0);
    auto node = rclcpp::Node::make_shared("px4_offboard_thread_test", options);
    const auto owner = std::this_thread::get_id();
    unsigned cancellations = 0;
    ego_planner::Px4Offboard guard;
    guard.init(*node, [&] {
      require(std::this_thread::get_id() == owner, "Cancellation ran off the owner thread");
      ++cancellations;
    });
    StatusPublisher sender(*node);

    const auto discovery_deadline = std::chrono::steady_clock::now() + 5s;
    while (!guard.ready() && std::chrono::steady_clock::now() < discovery_deadline)
      std::this_thread::sleep_for(20ms);
    require(guard.ready(), "Status was not received independently of the owner");

    const auto generation = guard.generation();
    std::this_thread::sleep_for(3300ms);  // Simulate a planner callback exceeding the watchdog.
    require(!guard.poll() && guard.ready(), "Continuous status must prevent a false timeout");
    require(guard.publishIfCurrent(generation, true, [] {}), "An uninterrupted plan must remain valid");

    sender.mode = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_POSCTL;
    const auto transition_deadline = std::chrono::steady_clock::now() + 2s;
    while (guard.generation() == generation && std::chrono::steady_clock::now() < transition_deadline)
      std::this_thread::sleep_for(20ms);
    require(guard.generation() != generation, "Offboard exit was not latched");
    sender.mode = px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD;
    std::this_thread::sleep_for(150ms);
    require(!guard.publishIfCurrent(generation, true, [] {}), "Offboard reentry must not revive an old plan");
    require(cancellations == 0, "The status callback must not cancel planner state directly");
    require(guard.poll() && !guard.poll() && cancellations == 1, "The owner must consume the exit once");
    require(guard.ready(), "Fresh Offboard status must allow a new goal");

    sender.stop();
    std::this_thread::sleep_for(3300ms);
    require(guard.poll() && !guard.ready() && cancellations == 2, "Missing status must still cancel");
  }
  catch (const std::exception &error)
  {
    std::cerr << error.what() << '\n';
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
