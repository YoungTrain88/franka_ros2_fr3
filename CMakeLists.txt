cmake_minimum_required(VERSION 3.8)
project(my_franka_scripts)

# --- C++ 部分 ---
# 查找所有需要的ROS 2包
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 添加C++可执行文件
add_executable(pose_goal_node src/pose_goal_node.cpp)
# --- 添加新的诊断程序 ---
add_executable(check_params src/check_params.cpp)

ament_target_dependencies(
  check_params
  rclcpp
)



# 链接依赖库
ament_target_dependencies(
  pose_goal_node
  rclcpp
  moveit_ros_planning_interface
  tf2_geometry_msgs
)

# 安装可执行文件 (这是最关键的一行!)
install(
  TARGETS pose_goal_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS check_params
  DESTINATION lib/${PROJECT_NAME}
)
# --- Python部分保持不变 ---
find_package(ament_cmake_python REQUIRED)
#find_package(python3 REQUIRED)
ament_python_install_package(${PROJECT_NAME})

# 安装Python脚本
install(PROGRAMS
  my_franka_scripts/move_to_point_node.py
  my_franka_scripts/move_to_point_fixed.py
  my_franka_scripts/simple_move_to_point_node.py
  my_franka_scripts/pick_and_place_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
