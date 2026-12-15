#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <iostream>

#include <ego_planner/ego_replan_fsm.h>

using namespace ego_planner;

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("ego_planner_node");
  auto log_mode_sub = node->create_subscription<std_msgs::msg::String>(
    "/ngd/log_mode", rclcpp::QoS(1).reliable().transient_local(),
    [node](std_msgs::msg::String::ConstSharedPtr msg) {
      if (msg->data != "normal" && msg->data != "verbose") return;
      const auto level = msg->data == "verbose" ? rclcpp::Logger::Level::Debug : rclcpp::Logger::Level::Info;
      auto logger = node->get_logger();
      logger.set_level(level);
      rclcpp::get_logger("ego_planner").set_level(level);
      RCLCPP_INFO(logger, "[LOG_MODE_CHANGED] mode=%s", msg->data.c_str());
    });

  EGOReplanFSM rebo_replan;

  rebo_replan.init(node);

  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 3);
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();

  return 0;
}

// #include <ros/ros.h>
// #include <csignal>
// #include <visualization_msgs/Marker.h>

// #include <plan_manage/ego_replan_fsm.h>

// using namespace ego_planner;

// void SignalHandler(int signal) {
//   if(ros::isInitialized() && ros::isStarted() && ros::ok() && !ros::isShuttingDown()){
//     ros::shutdown();
//   }
// }

// int main(int argc, char **argv) {

//   signal(SIGINT, SignalHandler);
//   signal(SIGTERM,SignalHandler);

//   ros::init(argc, argv, "ego_planner_node", ros::init_options::NoSigintHandler);
//   ros::NodeHandle nh("~");

//   EGOReplanFSM rebo_replan;

//   rebo_replan.init(nh);

//   // ros::Duration(1.0).sleep();
//   ros::AsyncSpinner async_spinner(4);
//   async_spinner.start();
//   ros::waitForShutdown();

//   return 0;
// }
