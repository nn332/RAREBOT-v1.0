cmake_minimum_required(VERSION 3.10)
project(ks100e_hardware)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)

find_library(SOEM_LIB soem REQUIRED)
find_path(SOEM_INCLUDE_DIR soem/soem.h REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/ks100e_system.cpp
)

target_include_directories(${PROJECT_NAME} PRIVATE ${SOEM_INCLUDE_DIR})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  sensor_msgs
)

target_link_libraries(${PROJECT_NAME} ${SOEM_LIB} pthread rt)

pluginlib_export_plugin_description_file(hardware_interface ks100e_hardware.xml)

install(TARGETS ${PROJECT_NAME} DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# URDF 在 my_robot 包中，不在此安装
#add_executable(simple_driver src/simple_driver.cpp)
#target_include_directories(simple_driver PRIVATE ${SOEM_INCLUDE_DIR})
#ament_target_dependencies(simple_driver rclcpp sensor_msgs std_msgs)
#target_link_libraries(simple_driver ${SOEM_LIB} pthread rt)
#install(TARGETS simple_driver DESTINATION lib/${PROJECT_NAME})
ament_package()
