cmake_minimum_required(VERSION 3.8)
project(my_franka_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(franka_msgs REQUIRED)##
find_package(shape_msgs REQUIRED)##


add_executable(move_to_point_node src/move_to_point_node.cpp)##
add_executable(simple_move_to_point_node src/simple_move_to_point_node.cpp)##
add_executable(precision_balance_test src/precision_balance_test.cpp)##


target_include_directories(move_to_point_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(move_to_point_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

target_include_directories(simple_move_to_point_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(simple_move_to_point_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17

target_include_directories(precision_balance_test PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(precision_balance_test PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  move_to_point_node
  "rclcpp"
  "rclcpp_action"
  "moveit_msgs"
  "geometry_msgs"
  "tf2_geometry_msgs"
  "sensor_msgs"
  "franka_msgs"
)##

ament_target_dependencies(
  simple_move_to_point_node
  "rclcpp"
  "rclcpp_action"
  "moveit_msgs"
  "geometry_msgs"
  "tf2_geometry_msgs"
  "sensor_msgs"
  "franka_msgs"
  "shape_msgs"
)##

ament_target_dependencies(
  precision_balance_test
  "rclcpp"
  "rclcpp_action"
  "moveit_msgs"
  "geometry_msgs"
  "tf2_geometry_msgs"
  "sensor_msgs"
  "franka_msgs"
  "shape_msgs"
)##

install(TARGETS move_to_point_node simple_move_to_point_node precision_balance_test
  DESTINATION lib/${PROJECT_NAME})##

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
endif()

ament_package()
