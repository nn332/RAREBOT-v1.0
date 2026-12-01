// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from robot_kinematics:msg/FKSolution.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "robot_kinematics/msg/detail/fk_solution__rosidl_typesupport_introspection_c.h"
#include "robot_kinematics/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "robot_kinematics/msg/detail/fk_solution__functions.h"
#include "robot_kinematics/msg/detail/fk_solution__struct.h"


// Include directives for member types
// Member `pose`
#include "geometry_msgs/msg/pose.h"
// Member `pose`
#include "geometry_msgs/msg/detail/pose__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  robot_kinematics__msg__FKSolution__init(message_memory);
}

void robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_fini_function(void * message_memory)
{
  robot_kinematics__msg__FKSolution__fini(message_memory);
}

size_t robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__size_function__FKSolution__joint_angles(
  const void * untyped_member)
{
  (void)untyped_member;
  return 6;
}

const void * robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__get_const_function__FKSolution__joint_angles(
  const void * untyped_member, size_t index)
{
  const double * member =
    (const double *)(untyped_member);
  return &member[index];
}

void * robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__get_function__FKSolution__joint_angles(
  void * untyped_member, size_t index)
{
  double * member =
    (double *)(untyped_member);
  return &member[index];
}

void robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__fetch_function__FKSolution__joint_angles(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const double * item =
    ((const double *)
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__get_const_function__FKSolution__joint_angles(untyped_member, index));
  double * value =
    (double *)(untyped_value);
  *value = *item;
}

void robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__assign_function__FKSolution__joint_angles(
  void * untyped_member, size_t index, const void * untyped_value)
{
  double * item =
    ((double *)
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__get_function__FKSolution__joint_angles(untyped_member, index));
  const double * value =
    (const double *)(untyped_value);
  *item = *value;
}

static rosidl_typesupport_introspection_c__MessageMember robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_member_array[2] = {
  {
    "joint_angles",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_DOUBLE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message
    true,  // is array
    6,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__msg__FKSolution, joint_angles),  // bytes offset in struct
    NULL,  // default value
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__size_function__FKSolution__joint_angles,  // size() function pointer
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__get_const_function__FKSolution__joint_angles,  // get_const(index) function pointer
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__get_function__FKSolution__joint_angles,  // get(index) function pointer
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__fetch_function__FKSolution__joint_angles,  // fetch(index, &value) function pointer
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__assign_function__FKSolution__joint_angles,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "pose",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__msg__FKSolution, pose),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_members = {
  "robot_kinematics__msg",  // message namespace
  "FKSolution",  // message name
  2,  // number of fields
  sizeof(robot_kinematics__msg__FKSolution),
  robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_member_array,  // message members
  robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_init_function,  // function to initialize message memory (memory has to be allocated)
  robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_type_support_handle = {
  0,
  &robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_robot_kinematics
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, msg, FKSolution)() {
  robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, geometry_msgs, msg, Pose)();
  if (!robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_type_support_handle.typesupport_identifier) {
    robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &robot_kinematics__msg__FKSolution__rosidl_typesupport_introspection_c__FKSolution_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
