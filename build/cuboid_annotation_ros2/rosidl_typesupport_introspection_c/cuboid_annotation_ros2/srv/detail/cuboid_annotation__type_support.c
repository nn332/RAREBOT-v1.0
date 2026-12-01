// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__rosidl_typesupport_introspection_c.h"
#include "cuboid_annotation_ros2/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__functions.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.h"


// Include directives for member types
// Member `image_path`
#include "rosidl_runtime_c/string_functions.h"
// Member `camera_matrix`
// Member `dist_coeffs`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(message_memory);
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_fini_function(void * message_memory)
{
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(message_memory);
}

size_t cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Request__camera_matrix(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Request__camera_matrix(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Request__camera_matrix(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Request__camera_matrix(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Request__camera_matrix(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Request__camera_matrix(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Request__camera_matrix(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Request__camera_matrix(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

size_t cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Request__dist_coeffs(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Request__dist_coeffs(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Request__dist_coeffs(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Request__dist_coeffs(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Request__dist_coeffs(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Request__dist_coeffs(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Request__dist_coeffs(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Request__dist_coeffs(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_member_array[6] = {
  {
    "image_path",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request, image_path),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "camera_matrix",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request, camera_matrix),  // bytes offset in struct
    NULL,  // default value
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Request__camera_matrix,  // size() function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Request__camera_matrix,  // get_const(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Request__camera_matrix,  // get(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Request__camera_matrix,  // fetch(index, &value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Request__camera_matrix,  // assign(index, value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Request__camera_matrix  // resize(index) function pointer
  },
  {
    "dist_coeffs",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request, dist_coeffs),  // bytes offset in struct
    NULL,  // default value
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Request__dist_coeffs,  // size() function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Request__dist_coeffs,  // get_const(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Request__dist_coeffs,  // get(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Request__dist_coeffs,  // fetch(index, &value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Request__dist_coeffs,  // assign(index, value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Request__dist_coeffs  // resize(index) function pointer
  },
  {
    "object_width",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request, object_width),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "object_height",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request, object_height),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "object_depth",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request, object_depth),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_members = {
  "cuboid_annotation_ros2__srv",  // message namespace
  "CuboidAnnotation_Request",  // message name
  6,  // number of fields
  sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request),
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_member_array,  // message members
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_type_support_handle = {
  0,
  &cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_cuboid_annotation_ros2
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)() {
  if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_type_support_handle.typesupport_identifier) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &cuboid_annotation_ros2__srv__CuboidAnnotation_Request__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__rosidl_typesupport_introspection_c.h"
// already included above
// #include "cuboid_annotation_ros2/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__functions.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.h"


// Include directives for member types
// Member `object_points`
// Member `rvec`
// Member `tvec`
// already included above
// #include "rosidl_runtime_c/primitives_sequence_functions.h"
// Member `message`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(message_memory);
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_fini_function(void * message_memory)
{
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(message_memory);
}

size_t cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Response__object_points(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__object_points(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__object_points(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Response__object_points(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__object_points(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Response__object_points(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__object_points(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Response__object_points(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

size_t cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Response__rvec(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__rvec(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__rvec(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Response__rvec(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__rvec(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Response__rvec(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__rvec(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Response__rvec(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

size_t cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Response__tvec(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__tvec(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__tvec(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Response__tvec(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__tvec(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Response__tvec(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__tvec(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Response__tvec(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_member_array[5] = {
  {
    "object_points",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response, object_points),  // bytes offset in struct
    NULL,  // default value
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Response__object_points,  // size() function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__object_points,  // get_const(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__object_points,  // get(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Response__object_points,  // fetch(index, &value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Response__object_points,  // assign(index, value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Response__object_points  // resize(index) function pointer
  },
  {
    "rvec",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response, rvec),  // bytes offset in struct
    NULL,  // default value
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Response__rvec,  // size() function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__rvec,  // get_const(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__rvec,  // get(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Response__rvec,  // fetch(index, &value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Response__rvec,  // assign(index, value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Response__rvec  // resize(index) function pointer
  },
  {
    "tvec",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response, tvec),  // bytes offset in struct
    NULL,  // default value
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__size_function__CuboidAnnotation_Response__tvec,  // size() function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_const_function__CuboidAnnotation_Response__tvec,  // get_const(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__get_function__CuboidAnnotation_Response__tvec,  // get(index) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__fetch_function__CuboidAnnotation_Response__tvec,  // fetch(index, &value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__assign_function__CuboidAnnotation_Response__tvec,  // assign(index, value) function pointer
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__resize_function__CuboidAnnotation_Response__tvec  // resize(index) function pointer
  },
  {
    "success",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_BOOLEAN,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response, success),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "message",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response, message),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_members = {
  "cuboid_annotation_ros2__srv",  // message namespace
  "CuboidAnnotation_Response",  // message name
  5,  // number of fields
  sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response),
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_member_array,  // message members
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_type_support_handle = {
  0,
  &cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_cuboid_annotation_ros2
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)() {
  if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_type_support_handle.typesupport_identifier) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &cuboid_annotation_ros2__srv__CuboidAnnotation_Response__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "cuboid_annotation_ros2/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_members = {
  "cuboid_annotation_ros2__srv",  // service namespace
  "CuboidAnnotation",  // service name
  // these two fields are initialized below on the first access
  NULL,  // request message
  // cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_Request_message_type_support_handle,
  NULL  // response message
  // cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_Response_message_type_support_handle
};

static rosidl_service_type_support_t cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_type_support_handle = {
  0,
  &cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_members,
  get_service_typesupport_handle_function,
};

// Forward declaration of request/response type support functions
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)();

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)();

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_cuboid_annotation_ros2
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation)() {
  if (!cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_type_support_handle.typesupport_identifier) {
    cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)()->data;
  }

  return &cuboid_annotation_ros2__srv__detail__cuboid_annotation__rosidl_typesupport_introspection_c__CuboidAnnotation_service_type_support_handle;
}
