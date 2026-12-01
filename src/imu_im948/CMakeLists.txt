cmake_minimum_required(VERSION 3.8)
project(imu_im948)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(serial REQUIRED)

# 头文件路径
include_directories(include)

# ===== IM948 串口协议库 =====
add_library(im948_cmd src/im948_CMD.cpp)
target_include_directories(im948_cmd PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(im948_cmd rclcpp sensor_msgs)

# ===== 主节点 =====
add_executable(imu_node src/imu_node.cpp)
target_link_libraries(imu_node im948_cmd)
ament_target_dependencies(imu_node rclcpp sensor_msgs serial)

# 安装
install(TARGETS imu_node
  DESTINATION lib/${PROJECT_NAME})

ament_package()