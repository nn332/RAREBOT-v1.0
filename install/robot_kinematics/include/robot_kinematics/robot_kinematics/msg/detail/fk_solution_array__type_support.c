// generated from rosidl_typesupport_introspection_c/resource/idl__type_support.c.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice

#include <stddef.h>
#include "robot_kinematics/msg/detail/fk_solution_array__rosidl_typesupport_introspection_c.h"
#include "robot_kinematics/msg/rosidl_typesupport_introspection_c__visibility_control.h"
#include "rosidl_typesupport_introspection_c/field_types.h"
#include "rosidl_typesupport_introspection_c/identifier.h"
#include "rosidl_typesupport_introspection_c/message_introspection.h"
#include "robot_kinematics/msg/detail/fk_solution_array__functions.h"
#include "robot_kinematics/msg/detail/fk_solution_array__struct.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/header.h"
// Member `header`
#include "std_msgs/msg/detail/header__rosidl_typesupport_introspection_c.h"
// Member `solutions`
#include "robot_kinematics/msg/fk_solution.h"
// Member `solutions`
#include "robot_kinematics/msg/detail/fk_solution__rosidl_typesupport_introspection_c.h"

#ifdef __cplusplus
extern "C"
{
#endif

void robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_init_function(
  void * message_memory, enum rosidl_runtime_c__message_initialization _init)
{
  // TODO(karsten1987): initializers are not yet implemented for typesupport c
  // see https://github.com/ros2/ros2/issues/397
  (void) _init;
  robot_kinematics__msg__FKSolutionArray__init(message_memory);
}

void robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_fini_function(void * message_memory)
{
  robot_kinematics__msg__FKSolutionArray__fini(message_memory);
}

size_t robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__size_function__FKSolutionArray__solutions(
  const void * untyped_member)
{
  const robot_kinematics__msg__FKSolution__Sequence * member =
    (const robot_kinematics__msg__FKSolution__Sequence *)(untyped_member);
  return member->size;
}

const void * robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__get_const_function__FKSolutionArray__solutions(
  const void * untyped_member, size_t index)
{
  const robot_kinematics__msg__FKSolution__Sequence * member =
    (const robot_kinematics__msg__FKSolution__Sequence *)(untyped_member);
  return &member->data[index];
}

void * robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__get_function__FKSolutionArray__solutions(
  void * untyped_member, size_t index)
{
  robot_kinematics__msg__FKSolution__Sequence * member =
    (robot_kinematics__msg__FKSolution__Sequence *)(untyped_member);
  return &member->data[index];
}

void robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__fetch_function__FKSolutionArray__solutions(
  const void * untyped_member, size_t index, void * untyped_value)
{
  const robot_kinematics__msg__FKSolution * item =
    ((const robot_kinematics__msg__FKSolution *)
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__get_const_function__FKSolutionArray__solutions(untyped_member, index));
  robot_kinematics__msg__FKSolution * value =
    (robot_kinematics__msg__FKSolution *)(untyped_value);
  *value = *item;
}

void robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__assign_function__FKSolutionArray__solutions(
  void * untyped_member, size_t index, const void * untyped_value)
{
  robot_kinematics__msg__FKSolution * item =
    ((robot_kinematics__msg__FKSolution *)
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__get_function__FKSolutionArray__solutions(untyped_member, index));
  const robot_kinematics__msg__FKSolution * value =
    (const robot_kinematics__msg__FKSolution *)(untyped_value);
  *item = *value;
}

bool robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__resize_function__FKSolutionArray__solutions(
  void * untyped_member, size_t size)
{
  robot_kinematics__msg__FKSolution__Sequence * member =
    (robot_kinematics__msg__FKSolution__Sequence *)(untyped_member);
  robot_kinematics__msg__FKSolution__Sequence__fini(member);
  return robot_kinematics__msg__FKSolution__Sequence__init(member, size);
}

static rosidl_typesupport_introspection_c__MessageMember robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_member_array[2] = {
  {
    "header",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    false,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__msg__FKSolutionArray, header),  // bytes offset in struct
    NULL,  // default value
    NULL,  // size() function pointer
    NULL,  // get_const(index) function pointer
    NULL,  // get(index) function pointer
    NULL,  // fetch(index, &value) function pointer
    NULL,  // assign(index, value) function pointer
    NULL  // resize(index) function pointer
  },
  {
    "solutions",  // name
    rosidl_typesupport_introspection_c__ROS_TYPE_MESSAGE,  // type
    0,  // upper bound of string
    NULL,  // members of sub message (initialized later)
    true,  // is array
    0,  // array size
    false,  // is upper bound
    offsetof(robot_kinematics__msg__FKSolutionArray, solutions),  // bytes offset in struct
    NULL,  // default value
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__size_function__FKSolutionArray__solutions,  // size() function pointer
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__get_const_function__FKSolutionArray__solutions,  // get_const(index) function pointer
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__get_function__FKSolutionArray__solutions,  // get(index) function pointer
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__fetch_function__FKSolutionArray__solutions,  // fetch(index, &value) function pointer
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__assign_function__FKSolutionArray__solutions,  // assign(index, value) function pointer
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__resize_function__FKSolutionArray__solutions  // resize(index) function pointer
  }
};

static const rosidl_typesupport_introspection_c__MessageMembers robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_members = {
  "robot_kinematics__msg",  // message namespace
  "FKSolutionArray",  // message name
  2,  // number of fields
  sizeof(robot_kinematics__msg__FKSolutionArray),
  robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_member_array,  // message members
  robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_init_function,  // function to initialize message memory (memory has to be allocated)
  robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_fini_function  // function to terminate message instance (will not free memory)
};

// this is not const since it must be initialized on first access
// since C does not allow non-integral compile-time constants
static rosidl_message_type_support_t robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_type_support_handle = {
  0,
  &robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_members,
  get_message_typesupport_handle_function,
};

ROSIDL_TYPESUPPORT_INTROSPECTION_C_EXPORT_robot_kinematics
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, msg, FKSolutionArray)() {
  robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_member_array[0].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, std_msgs, msg, Header)();
  robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_member_array[1].members_ =
    ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_c, robot_kinematics, msg, FKSolution)();
  if (!robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_type_support_handle.typesupport_identifier) {
    robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_type_support_handle.typesupport_identifier =
      rosidl_typesupport_introspection_c__identifier;
  }
  return &robot_kinematics__msg__FKSolutionArray__rosidl_typesupport_introspection_c__FKSolutionArray_message_type_support_handle;
}
#ifdef __cplusplus
}
#endif
