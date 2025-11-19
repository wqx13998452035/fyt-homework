cmake_minimum_required(VERSION 3.8)
project(robot_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)                  # rclcpp 核心库
find_package(rclcpp_action REQUIRED)           # 动作通信库
find_package(tf2 REQUIRED)                     # tf2 基础库
find_package(tf2_ros REQUIRED)                 # tf2 ros 接口
find_package(geometry_msgs REQUIRED)           # 几何消息类型
find_package(robot_interfaces REQUIRED) 
add_executable(robot_controller_node src/robot_controller_node.cpp)
ament_target_dependencies(robot_controller_node
  rclcpp
  rclcpp_action
  tf2
  tf2_ros
  geometry_msgs
  robot_interfaces
)
install(TARGETS
  robot_controller_node
  DESTINATION lib/${PROJECT_NAME})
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
