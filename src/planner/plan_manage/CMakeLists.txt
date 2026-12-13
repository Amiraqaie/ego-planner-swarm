cmake_minimum_required(VERSION 3.8)
project(ego_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE "Release")

add_compile_options(-Wall -O3 -g)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
# When building the NGD image, source its host workspace to enable detailed goal checks.
find_package(ego_planner_interfaces REQUIRED)
find_package(plan_env REQUIRED)
find_package(path_searching REQUIRED)
find_package(bspline_opt REQUIRED)
find_package(traj_utils REQUIRED COMPONENTS traj_utils_lib)
find_package(cv_bridge REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(octomap REQUIRED)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  add_executable(inflation_escape_test test/inflation_escape_test.cpp)
  target_link_libraries(inflation_escape_test Eigen3::Eigen octomap octomath)
  add_test(NAME inflation_escape COMMAND inflation_escape_test)
  add_executable(px4_offboard_thread_test test/px4_offboard_thread_test.cpp)
  target_include_directories(px4_offboard_thread_test PRIVATE include)
  ament_target_dependencies(px4_offboard_thread_test rclcpp px4_msgs)
  add_test(NAME px4_offboard_thread COMMAND px4_offboard_thread_test)

  add_executable(local_spline_extrema_test test/test_local_spline_extrema.cpp)
  target_include_directories(local_spline_extrema_test PRIVATE include)
  add_test(NAME local_spline_extrema COMMAND local_spline_extrema_test)
  add_executable(local_qp_repair_test test/test_local_qp_repair.cpp)
  target_include_directories(local_qp_repair_test PRIVATE include)
  add_test(NAME local_qp_repair COMMAND local_qp_repair_test)
  add_executable(trajectory_quality_test test/test_trajectory_quality.cpp)
  ament_target_dependencies(trajectory_quality_test bspline_opt)
  add_test(NAME trajectory_quality COMMAND trajectory_quality_test)
endif()

include_directories(
  include
  SYSTEM
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
)

add_executable(ego_planner_node
  src/ego_planner_node.cpp 
  src/ego_replan_fsm.cpp
  src/planner_manager.cpp
)

# target_link_libraries(ego_planner_node
#   traj_utils_lib
# )

ament_target_dependencies(ego_planner_node 
                          std_msgs px4_msgs
                          rclcpp nav_msgs visualization_msgs 
                          geometry_msgs quadrotor_msgs 
                          plan_env path_searching 
                          bspline_opt traj_utils 
                          cv_bridge pcl_conversions
                          octomap_msgs octomap
                          )

ament_target_dependencies(ego_planner_node ego_planner_interfaces std_srvs)

find_library(TRAJ_UTILS_LIB traj_utils_lib PATHS ${traj_utils_LIBRARY_DIRS})

target_link_libraries(ego_planner_node
    ${TRAJ_UTILS_LIB}
    ${OCTOMAP_LIBRARIES}
)

add_executable(traj_server src/traj_server.cpp)

ament_target_dependencies(traj_server 
                          std_msgs px4_msgs
                          rclcpp rclcpp_action ego_planner_interfaces nav_msgs
                          visualization_msgs geometry_msgs 
                          quadrotor_msgs plan_env 
                          path_searching bspline_opt 
                          traj_utils cv_bridge pcl_conversions)

# Install targets
install(
  TARGETS ego_planner_node traj_server
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 launch 文件
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

ament_package()
