// generated from rosidl_typesupport_introspection_cpp/resource/idl__type_support.cpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#include "array"
#include "cstddef"
#include "string"
#include "vector"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_interface/macros.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
#include "rosidl_typesupport_introspection_cpp/field_types.hpp"
#include "rosidl_typesupport_introspection_cpp/identifier.hpp"
#include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

void CuboidAnnotation_Request_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) cuboid_annotation_ros2::srv::CuboidAnnotation_Request(_init);
}

void CuboidAnnotation_Request_fini_function(void * message_memory)
{
  auto typed_message = static_cast<cuboid_annotation_ros2::srv::CuboidAnnotation_Request *>(message_memory);
  typed_message->~CuboidAnnotation_Request();
}

size_t size_function__CuboidAnnotation_Request__camera_matrix(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<double> *>(untyped_member);
  return member->size();
}

const void * get_const_function__CuboidAnnotation_Request__camera_matrix(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<double> *>(untyped_member);
  return &member[index];
}

void * get_function__CuboidAnnotation_Request__camera_matrix(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<double> *>(untyped_member);
  return &member[index];
}

void fetch_function__CuboidAnnotation_Request__camera_matrix(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const double *>(
    get_const_function__CuboidAnnotation_Request__camera_matrix(untyped_member, index));
  auto & value = *reinterpret_cast<double *>(untyped_value);
  value = item;
}

void assign_function__CuboidAnnotation_Request__camera_matrix(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<double *>(
    get_function__CuboidAnnotation_Request__camera_matrix(untyped_member, index));
  const auto & value = *reinterpret_cast<const double *>(untyped_value);
  item = value;
}

void resize_function__CuboidAnnotation_Request__camera_matrix(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<double> *>(untyped_member);
  member->resize(size);
}

size_t size_function__CuboidAnnotation_Request__dist_coeffs(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<double> *>(untyped_member);
  return member->size();
}

const void * get_const_function__CuboidAnnotation_Request__dist_coeffs(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<double> *>(untyped_member);
  return &member[index];
}

void * get_function__CuboidAnnotation_Request__dist_coeffs(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<double> *>(untyped_member);
  return &member[index];
}

void fetch_function__CuboidAnnotation_Request__dist_coeffs(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const double *>(
    get_const_function__CuboidAnnotation_Request__dist_coeffs(untyped_member, index));
  auto & value = *reinterpret_cast<double *>(untyped_value);
  value = item;
}

void assign_function__CuboidAnnotation_Request__dist_coeffs(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<double *>(
    get_function__CuboidAnnotation_Request__dist_coeffs(untyped_member, index));
  const auto & value = *reinterpret_cast<const double *>(untyped_value);
  item = value;
}

void resize_function__CuboidAnnotation_Request__dist_coeffs(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<double> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember CuboidAnnotation_Request_message_member_array[6] = {
  {
    "image_path",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request, image_path),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "camera_matrix",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request, camera_matrix),  // bytes offset in struct
    nullptr,  // default value
    size_function__CuboidAnnotation_Request__camera_matrix,  // size() function pointer
    get_const_function__CuboidAnnotation_Request__camera_matrix,  // get_const(index) function pointer
    get_function__CuboidAnnotation_Request__camera_matrix,  // get(index) function pointer
    fetch_function__CuboidAnnotation_Request__camera_matrix,  // fetch(index, &value) function pointer
    assign_function__CuboidAnnotation_Request__camera_matrix,  // assign(index, value) function pointer
    resize_function__CuboidAnnotation_Request__camera_matrix  // resize(index) function pointer
  },
  {
    "dist_coeffs",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request, dist_coeffs),  // bytes offset in struct
    nullptr,  // default value
    size_function__CuboidAnnotation_Request__dist_coeffs,  // size() function pointer
    get_const_function__CuboidAnnotation_Request__dist_coeffs,  // get_const(index) function pointer
    get_function__CuboidAnnotation_Request__dist_coeffs,  // get(index) function pointer
    fetch_function__CuboidAnnotation_Request__dist_coeffs,  // fetch(index, &value) function pointer
    assign_function__CuboidAnnotation_Request__dist_coeffs,  // assign(index, value) function pointer
    resize_function__CuboidAnnotation_Request__dist_coeffs  // resize(index) function pointer
  },
  {
    "object_width",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request, object_width),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "object_height",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request, object_height),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "object_depth",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request, object_depth),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers CuboidAnnotation_Request_message_members = {
  "cuboid_annotation_ros2::srv",  // message namespace
  "CuboidAnnotation_Request",  // message name
  6,  // number of fields
  sizeof(cuboid_annotation_ros2::srv::CuboidAnnotation_Request),
  CuboidAnnotation_Request_message_member_array,  // message members
  CuboidAnnotation_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  CuboidAnnotation_Request_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t CuboidAnnotation_Request_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &CuboidAnnotation_Request_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>()
{
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_introspection_cpp::CuboidAnnotation_Request_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)() {
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_introspection_cpp::CuboidAnnotation_Request_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

// already included above
// #include "array"
// already included above
// #include "cstddef"
// already included above
// #include "string"
// already included above
// #include "vector"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/field_types.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_introspection.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

void CuboidAnnotation_Response_init_function(
  void * message_memory, rosidl_runtime_cpp::MessageInitialization _init)
{
  new (message_memory) cuboid_annotation_ros2::srv::CuboidAnnotation_Response(_init);
}

void CuboidAnnotation_Response_fini_function(void * message_memory)
{
  auto typed_message = static_cast<cuboid_annotation_ros2::srv::CuboidAnnotation_Response *>(message_memory);
  typed_message->~CuboidAnnotation_Response();
}

size_t size_function__CuboidAnnotation_Response__object_points(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<double> *>(untyped_member);
  return member->size();
}

const void * get_const_function__CuboidAnnotation_Response__object_points(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<double> *>(untyped_member);
  return &member[index];
}

void * get_function__CuboidAnnotation_Response__object_points(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<double> *>(untyped_member);
  return &member[index];
}

void fetch_function__CuboidAnnotation_Response__object_points(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const double *>(
    get_const_function__CuboidAnnotation_Response__object_points(untyped_member, index));
  auto & value = *reinterpret_cast<double *>(untyped_value);
  value = item;
}

void assign_function__CuboidAnnotation_Response__object_points(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<double *>(
    get_function__CuboidAnnotation_Response__object_points(untyped_member, index));
  const auto & value = *reinterpret_cast<const double *>(untyped_value);
  item = value;
}

void resize_function__CuboidAnnotation_Response__object_points(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<double> *>(untyped_member);
  member->resize(size);
}

size_t size_function__CuboidAnnotation_Response__rvec(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<double> *>(untyped_member);
  return member->size();
}

const void * get_const_function__CuboidAnnotation_Response__rvec(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<double> *>(untyped_member);
  return &member[index];
}

void * get_function__CuboidAnnotation_Response__rvec(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<double> *>(untyped_member);
  return &member[index];
}

void fetch_function__CuboidAnnotation_Response__rvec(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const double *>(
    get_const_function__CuboidAnnotation_Response__rvec(untyped_member, index));
  auto & value = *reinterpret_cast<double *>(untyped_value);
  value = item;
}

void assign_function__CuboidAnnotation_Response__rvec(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<double *>(
    get_function__CuboidAnnotation_Response__rvec(untyped_member, index));
  const auto & value = *reinterpret_cast<const double *>(untyped_value);
  item = value;
}

void resize_function__CuboidAnnotation_Response__rvec(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<double> *>(untyped_member);
  member->resize(size);
}

size_t size_function__CuboidAnnotation_Response__tvec(const void * untyped_member)
{
  const auto * member = reinterpret_cast<const std::vector<double> *>(untyped_member);
  return member->size();
}

const void * get_const_function__CuboidAnnotation_Response__tvec(const void * untyped_member, size_t index)
{
  const auto & member =
    *reinterpret_cast<const std::vector<double> *>(untyped_member);
  return &member[index];
}

void * get_function__CuboidAnnotation_Response__tvec(void * untyped_member, size_t index)
{
  auto & member =
    *reinterpret_cast<std::vector<double> *>(untyped_member);
  return &member[index];
}

void fetch_function__CuboidAnnotation_Response__tvec(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const auto & item = *reinterpret_cast<const double *>(
    get_const_function__CuboidAnnotation_Response__tvec(untyped_member, index));
  auto & value = *reinterpret_cast<double *>(untyped_value);
  value = item;
}

void assign_function__CuboidAnnotation_Response__tvec(
  void * untyped_member, size_t index, const void * untyped_value)
{
  auto & item = *reinterpret_cast<double *>(
    get_function__CuboidAnnotation_Response__tvec(untyped_member, index));
  const auto & value = *reinterpret_cast<const double *>(untyped_value);
  item = value;
}

void resize_function__CuboidAnnotation_Response__tvec(void * untyped_member, size_t size)
{
  auto * member =
    reinterpret_cast<std::vector<double> *>(untyped_member);
  member->resize(size);
}

static const ::rosidl_typesupport_introspection_cpp::MessageMember CuboidAnnotation_Response_message_member_array[5] = {
  {
    "object_points",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Response, object_points),  // bytes offset in struct
    nullptr,  // default value
    size_function__CuboidAnnotation_Response__object_points,  // size() function pointer
    get_const_function__CuboidAnnotation_Response__object_points,  // get_const(index) function pointer
    get_function__CuboidAnnotation_Response__object_points,  // get(index) function pointer
    fetch_function__CuboidAnnotation_Response__object_points,  // fetch(index, &value) function pointer
    assign_function__CuboidAnnotation_Response__object_points,  // assign(index, value) function pointer
    resize_function__CuboidAnnotation_Response__object_points  // resize(index) function pointer
  },
  {
    "rvec",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Response, rvec),  // bytes offset in struct
    nullptr,  // default value
    size_function__CuboidAnnotation_Response__rvec,  // size() function pointer
    get_const_function__CuboidAnnotation_Response__rvec,  // get_const(index) function pointer
    get_function__CuboidAnnotation_Response__rvec,  // get(index) function pointer
    fetch_function__CuboidAnnotation_Response__rvec,  // fetch(index, &value) function pointer
    assign_function__CuboidAnnotation_Response__rvec,  // assign(index, value) function pointer
    resize_function__CuboidAnnotation_Response__rvec  // resize(index) function pointer
  },
  {
    "tvec",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Response, tvec),  // bytes offset in struct
    nullptr,  // default value
    size_function__CuboidAnnotation_Response__tvec,  // size() function pointer
    get_const_function__CuboidAnnotation_Response__tvec,  // get_const(index) function pointer
    get_function__CuboidAnnotation_Response__tvec,  // get(index) function pointer
    fetch_function__CuboidAnnotation_Response__tvec,  // fetch(index, &value) function pointer
    assign_function__CuboidAnnotation_Response__tvec,  // assign(index, value) function pointer
    resize_function__CuboidAnnotation_Response__tvec  // resize(index) function pointer
  },
  {
    "success",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Response, success),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  },
  {
    "message",  // name
    ::rosidl_typesupport_introspection_cpp::ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    nullptr,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2::srv::CuboidAnnotation_Response, message),  // bytes offset in struct
    nullptr,  // default value
    nullptr,  // size() function pointer
    nullptr,  // get_const(index) function pointer
    nullptr,  // get(index) function pointer
    nullptr,  // fetch(index, &value) function pointer
    nullptr,  // assign(index, value) function pointer
    nullptr  // resize(index) function pointer
  }
};

static const ::rosidl_typesupport_introspection_cpp::MessageMembers CuboidAnnotation_Response_message_members = {
  "cuboid_annotation_ros2::srv",  // message namespace
  "CuboidAnnotation_Response",  // message name
  5,  // number of fields
  sizeof(cuboid_annotation_ros2::srv::CuboidAnnotation_Response),
  CuboidAnnotation_Response_message_member_array,  // message members
  CuboidAnnotation_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  CuboidAnnotation_Response_fini_function  // function to terminate message instance (will not free memory)
};

static const rosidl_message_type_support_t CuboidAnnotation_Response_message_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &CuboidAnnotation_Response_message_members,
  get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>()
{
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_introspection_cpp::CuboidAnnotation_Response_message_type_support_handle;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)() {
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_introspection_cpp::CuboidAnnotation_Response_message_type_support_handle;
}

#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_interface/macros.h"
// already included above
// #include "rosidl_typesupport_introspection_cpp/visibility_control.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_introspection_cpp/message_type_support_decl.hpp"
#include "rosidl_typesupport_introspection_cpp/service_introspection.hpp"
#include "rosidl_typesupport_introspection_cpp/service_type_support_decl.hpp"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace rosidl_typesupport_introspection_cpp
{

// this is intentionally not const to allow initialization later to prevent an initialization race
static ::rosidl_typesupport_introspection_cpp::ServiceMembers CuboidAnnotation_service_members = {
  "cuboid_annotation_ros2::srv",  // service namespace
  "CuboidAnnotation",  // service name
  // these two fields are initialized below on the first access
  // see get_service_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation>()
  nullptr,  // request message
  nullptr  // response message
};

static const rosidl_service_type_support_t CuboidAnnotation_service_type_support_handle = {
  ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  &CuboidAnnotation_service_members,
  get_service_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_introspection_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2


namespace rosidl_typesupport_introspection_cpp
{

template<>
ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation>()
{
  // get a handle to the value to be returned
  auto service_type_support =
    &::cuboid_annotation_ros2::srv::rosidl_typesupport_introspection_cpp::CuboidAnnotation_service_type_support_handle;
  // get a non-const and properly typed version of the data void *
  auto service_members = const_cast<::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
    static_cast<const ::rosidl_typesupport_introspection_cpp::ServiceMembers *>(
      service_type_support->data));
  // make sure that both the request_members_ and the response_members_ are initialized
  // if they are not, initialize them
  if (
    service_members->request_members_ == nullptr ||
    service_members->response_members_ == nullptr)
  {
    // initialize the request_members_ with the static function from the external library
    service_members->request_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request
      >()->data
      );
    // initialize the response_members_ with the static function from the external library
    service_members->response_members_ = static_cast<
      const ::rosidl_typesupport_introspection_cpp::MessageMembers *
      >(
      ::rosidl_typesupport_introspection_cpp::get_message_type_support_handle<
        ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response
      >()->data
      );
  }
  // finally return the properly initialized service_type_support handle
  return service_type_support;
}

}  // namespace rosidl_typesupport_introspection_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_INTROSPECTION_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation)() {
  return ::rosidl_typesupport_introspection_cpp::get_service_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation>();
}

#ifdef __cplusplus
}
#endif
