cmake_minimum_required(VERSION 3.8)
project(robot_bringup)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)

# 安装配置文件（YAML）到 install/robot_bringup/share/robot_bringup/config
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# 安装启动脚本（launch）到 install/robot_bringup/share/robot_bringup/launch
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()