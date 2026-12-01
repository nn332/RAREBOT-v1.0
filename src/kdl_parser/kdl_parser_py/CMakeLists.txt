cmake_minimum_required(VERSION 3.8)
project(kdl_parser_py)

# 使用 ament_cmake 而不是 catkin
find_package(ament_cmake REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter Development)
find_package(pybind11_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)

# 创建 Python 模块
ament_python_install_package(${PROJECT_NAME})

# 安装 Python 源文件
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/${PROJECT_NAME}
        DESTINATION ${PYTHON_INSTALL_DIR})

ament_package()
