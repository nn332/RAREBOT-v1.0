cmake_minimum_required(VERSION 3.8)
project(robot_kinematics)

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 生成服务接口 - 这是关键部分
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SolveIK.srv"
  "msg/FKSolution.msg"
  "msg/FKSolutionArray.msg"
  DEPENDENCIES geometry_msgs
)
include_directories(
  include
  ${rclcpp_INCLUDE_DIRS}
  ${moveit_core_INCLUDE_DIRS}
  ${moveit_ros_planning_INCLUDE_DIRS}
)

# 安装Python包 - 包含服务接口
install(DIRECTORY 
  ${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_py/${PROJECT_NAME}
  DESTINATION lib/${PYTHON_INSTALL_DIR}
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

# 安装自定义Python代码
install(DIRECTORY 
  "src/${PROJECT_NAME}"
  DESTINATION lib/${PYTHON_INSTALL_DIR}
  PATTERN "*.pyc" EXCLUDE
  PATTERN "__pycache__" EXCLUDE
)

# 安装可执行脚本
install(PROGRAMS
  src/${PROJECT_NAME}/moveit_solver_service.py
  src/${PROJECT_NAME}/ik_moveit_adapter.py
  src/${PROJECT_NAME}/test_ik_publisher.py
  src/${PROJECT_NAME}/ik_new.py
  src/${PROJECT_NAME}/forward_kinematics.py
  src/${PROJECT_NAME}/test_node.py
  src/${PROJECT_NAME}/fk_node.py
  src/${PROJECT_NAME}/ik_node.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装服务定义文件
install(
  DIRECTORY srv/
  DESTINATION share/${PROJECT_NAME}/srv
)
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
# 安装配置文件
install(
  DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

# 安装package.xml
install(
  FILES package.xml
  DESTINATION share/${PROJECT_NAME}/
)


# 导出依赖和功能包信息
ament_export_dependencies(geometry_msgs moveit_core rosidl_default_runtime)
ament_package()
