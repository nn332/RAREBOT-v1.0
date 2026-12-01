// generated from rosidl_typesupport_fastrtps_cpp/resource/idl__rosidl_typesupport_fastrtps_cpp.hpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#ifndef CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
#define CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_

#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_interface/macros.h"
#include "cuboid_annotation_ros2/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

#include "fastcdr/Cdr.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
cdr_serialize(
  const cuboid_annotation_ros2::srv::CuboidAnnotation_Request & ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  cuboid_annotation_ros2::srv::CuboidAnnotation_Request & ros_message);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
get_serialized_size(
  const cuboid_annotation_ros2::srv::CuboidAnnotation_Request & ros_message,
  size_t current_alignment);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
max_serialized_size_CuboidAnnotation_Request(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

}  // namespace typesupport_fastrtps_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)();

#ifdef __cplusplus
}
#endif

// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "cuboid_annotation_ros2/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// already included above
// #include "fastcdr/Cdr.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace typesupport_fastrtps_cpp
{

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
cdr_serialize(
  const cuboid_annotation_ros2::srv::CuboidAnnotation_Response & ros_message,
  eprosima::fastcdr::Cdr & cdr);

bool
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  cuboid_annotation_ros2::srv::CuboidAnnotation_Response & ros_message);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
get_serialized_size(
  const cuboid_annotation_ros2::srv::CuboidAnnotation_Response & ros_message,
  size_t current_alignment);

size_t
ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
max_serialized_size_CuboidAnnotation_Response(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment);

}  // namespace typesupport_fastrtps_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
const rosidl_message_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)();

#ifdef __cplusplus
}
#endif

#include "rmw/types.h"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "cuboid_annotation_ros2/msg/rosidl_typesupport_fastrtps_cpp__visibility_control.h"

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_FASTRTPS_CPP_PUBLIC_cuboid_annotation_ros2
const rosidl_service_type_support_t *
  ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation)();

#ifdef __cplusplus
}
#endif

#endif  // CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__ROSIDL_TYPESUPPORT_FASTRTPS_CPP_HPP_
