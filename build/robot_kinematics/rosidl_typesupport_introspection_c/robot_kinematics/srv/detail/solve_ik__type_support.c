// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from robot_kinematics:srv/SolveIK.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "robot_kinematics/srv/detail/solve_ik__rosidl_typesupport_introspection_c.h"
#include "robot_kinematics/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "robot_kinematics/srv/detail/solve_ik__functions.h"
#include "robot_kinematics/srv/detail/solve_ik__struct.h"


// Include directives for member types
// Member `target_pose`
#include "geometry_msgs/msg/pose.h"
// Member `target_pose`
#include "geometry_msgs/msg/detail/pose__rosidl_typesupport_introspection_c.h"
// Member `joint_names`
#include "rosidl_runtime_c/string_functions.h"
// Member `seed_state`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  robot_kinematics__srv__SolveIK_Request__init(message_memory);
}

void robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_fini_function(void * message_memory)
{
  robot_kinematics__srv__SolveIK_Request__fini(message_memory);
}

size_t robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__size_function__SolveIK_Request__joint_names(
  const void * untyped_member)
{
  const rosidl_runtime_c__String__Sequence * member =
    (const rosidl_runtime_c__String__Sequence *)(untyped_member);
  return member->size;
}

const void * robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Request__joint_names(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__String__Sequence * member =
    (const rosidl_runtime_c__String__Sequence *)(untyped_member);
  return &member->data[index];
}

void * robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_function__SolveIK_Request__joint_names(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__String__Sequence * member =
    (rosidl_runtime_c__String__Sequence *)(untyped_member);
  return &member->data[index];
}

void robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__fetch_function__SolveIK_Request__joint_names(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const rosidl_runtime_c__String * item =
    ((const rosidl_runtime_c__String *)
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Request__joint_names(untyped_member, index));
  rosidl_runtime_c__String * value =
    (rosidl_runtime_c__String *)(untyped_value);
  *value = *item;
}

void robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__assign_function__SolveIK_Request__joint_names(
  void * untyped_member, size_t index, const void * untyped_value)
{
  rosidl_runtime_c__String * item =
    ((rosidl_runtime_c__String *)
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_function__SolveIK_Request__joint_names(untyped_member, index));
  const rosidl_runtime_c__String * value =
    (const rosidl_runtime_c__String *)(untyped_value);
  *item = *value;
}

bool robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__resize_function__SolveIK_Request__joint_names(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__String__Sequence * member =
    (rosidl_runtime_c__String__Sequence *)(untyped_member);
  rosidl_runtime_c__String__Sequence__fini(member);
  return rosidl_runtime_c__String__Sequence__init(member, size);
}

size_t robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__size_function__SolveIK_Request__seed_state(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Request__seed_state(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_function__SolveIK_Request__seed_state(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__fetch_function__SolveIK_Request__seed_state(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Request__seed_state(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__assign_function__SolveIK_Request__seed_state(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_function__SolveIK_Request__seed_state(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__resize_function__SolveIK_Request__seed_state(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_member_array[3] = {
  {
    "target_pose",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__srv__SolveIK_Request, target_pose),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "joint_names",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__srv__SolveIK_Request, joint_names),  // bytes offset in struct
    NULL,  // default value
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__size_function__SolveIK_Request__joint_names,  // size() function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Request__joint_names,  // get_const(index) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_function__SolveIK_Request__joint_names,  // get(index) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__fetch_function__SolveIK_Request__joint_names,  // fetch(index, &value) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__assign_function__SolveIK_Request__joint_names,  // assign(index, value) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__resize_function__SolveIK_Request__joint_names  // resize(index) function pointer
  },
  {
    "seed_state",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__srv__SolveIK_Request, seed_state),  // bytes offset in struct
    NULL,  // default value
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__size_function__SolveIK_Request__seed_state,  // size() function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Request__seed_state,  // get_const(index) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__get_function__SolveIK_Request__seed_state,  // get(index) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__fetch_function__SolveIK_Request__seed_state,  // fetch(index, &value) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__assign_function__SolveIK_Request__seed_state,  // assign(index, value) function pointer
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__resize_function__SolveIK_Request__seed_state  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_members = {
  "robot_kinematics__srv",  // message namespace
  "SolveIK_Request",  // message name
  3,  // number of fields
  sizeof(robot_kinematics__srv__SolveIK_Request),
  robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_member_array,  // message members
  robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_init_function,  // function to initialize message memory (memory has to be allocated)
  robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_type_support_handle = {
  0,
  &robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_robot_kinematics
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK_Request)() {
  robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, geometry_msgs, msg, Pose)();
  if (!robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_type_support_handle.typesupport_identifier) {
    robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &robot_kinematics__srv__SolveIK_Request__rosidl_typesupport_introspection_c__SolveIK_Request_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

// already included above
// #include <stddef.h>
// already included above
// #include "robot_kinematics/srv/detail/solve_ik__rosidl_typesupport_introspection_c.h"
// already included above
// #include "robot_kinematics/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "rosidl_typesupport_introspection_c/field_types.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
// already included above
// #include "rosidl_typesupport_introspection_c/message_introspection.h"
// already included above
// #include "robot_kinematics/srv/detail/solve_ik__functions.h"
// already included above
// #include "robot_kinematics/srv/detail/solve_ik__struct.h"


// Include directives for member types
// Member `solution`
// already included above
// #include "rosidl_runtime_c/primitives_sequence_functions.h"
// Member `error_msg`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

#ifdef __cplusplus
extern "C"
{
#endif

void robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  robot_kinematics__srv__SolveIK_Response__init(message_memory);
}

void robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_fini_function(void * message_memory)
{
  robot_kinematics__srv__SolveIK_Response__fini(message_memory);
}

size_t robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__size_function__SolveIK_Response__solution(
  const void * untyped_member)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return member->size;
}

const void * robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Response__solution(
  const void * untyped_member, size_t index)
{
  const rosidl_runtime_c__double__Sequence * member =
    (const rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void * robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__get_function__SolveIK_Response__solution(
  void * untyped_member, size_t index)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  return &member->data[index];
}

void robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__fetch_function__SolveIK_Response__solution(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Response__solution(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__assign_function__SolveIK_Response__solution(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__get_function__SolveIK_Response__solution(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

bool robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__resize_function__SolveIK_Response__solution(
  void * untyped_member, size_t size)
{
  rosidl_runtime_c__double__Sequence * member =
    (rosidl_runtime_c__double__Sequence *)(untyped_member);
  rosidl_runtime_c__double__Sequence__fini(member);
  return rosidl_runtime_c__double__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_member_array[3] = {
  {
    "solution",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__srv__SolveIK_Response, solution),  // bytes offset in struct
    NULL,  // default value
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__size_function__SolveIK_Response__solution,  // size() function pointer
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__get_const_function__SolveIK_Response__solution,  // get_const(index) function pointer
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__get_function__SolveIK_Response__solution,  // get(index) function pointer
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__fetch_function__SolveIK_Response__solution,  // fetch(index, &value) function pointer
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__assign_function__SolveIK_Response__solution,  // assign(index, value) function pointer
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__resize_function__SolveIK_Response__solution  // resize(index) function pointer
  },
  {
    "error_code",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_INT32,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__srv__SolveIK_Response, error_code),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "error_msg",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_STRING,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__srv__SolveIK_Response, error_msg),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_members = {
  "robot_kinematics__srv",  // message namespace
  "SolveIK_Response",  // message name
  3,  // number of fields
  sizeof(robot_kinematics__srv__SolveIK_Response),
  robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_member_array,  // message members
  robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_init_function,  // function to initialize message memory (memory has to be allocated)
  robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_type_support_handle = {
  0,
  &robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_robot_kinematics
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK_Response)() {
  if (!robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_type_support_handle.typesupport_identifier) {
    robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &robot_kinematics__srv__SolveIK_Response__rosidl_typesupport_introspection_c__SolveIK_Response_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif

#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "robot_kinematics/msg/rosidl_typesupport_introspection_c__visibility_control.h"
// already included above
// #include "robot_kinematics/srv/detail/solve_ik__rosidl_typesupport_introspection_c.h"
// already included above
// #include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/service_introspection.h"

// this is intentionally not const to allow initialization later to prevent an initialization race
static rosidl_typesupport_introspection_c__ServiceMembers robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_members = {
  "robot_kinematics__srv",  // service namespace
  "SolveIK",  // service name
  // these two fields are initialized below on the first access
  NULL,  // request message
  // robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_Request_message_type_support_handle,
  NULL  // response message
  // robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_Response_message_type_support_handle
};

static rosidl_service_type_support_t robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_type_support_handle = {
  0,
  &robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_members,
  get_service_typesupport_handle_function,
};

// Forward declaration of request/response type support functions
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK_Request)();

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK_Response)();

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_robot_kinematics
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK)() {
  if (!robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_type_support_handle.typesupport_identifier) {
    robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  rosidl_typesupport_introspection_c__ServiceMembers * service_members =
    (rosidl_typesupport_introspection_c__ServiceMembers *)robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_type_support_handle.data;

  if (!service_members->request_members_) {
    service_members->request_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK_Request)()->data;
  }
  if (!service_members->response_members_) {
    service_members->response_members_ =
      (const rosidl_typesupport_introspection_c__MessageMembers *)
      ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, srv, SolveIK_Response)()->data;
  }

  return &robot_kinematics__srv__detail__solve_ik__rosidl_typesupport_introspection_c__SolveIK_service_type_support_handle;
}
