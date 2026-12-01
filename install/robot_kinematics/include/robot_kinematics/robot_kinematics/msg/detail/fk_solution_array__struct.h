// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__STRUCT_H_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'solutions'
#include "robot_kinematics/msg/detail/fk_solution__struct.h"

/// Struct defined in msg/FKSolutionArray in the package robot_kinematics.
typedef struct robot_kinematics__msg__FKSolutionArray
{
  std_msgs__msg__Header header;
  robot_kinematics__msg__FKSolution__Sequence solutions;
} robot_kinematics__msg__FKSolutionArray;

// Struct for a sequence of robot_kinematics__msg__FKSolutionArray.
typedef struct robot_kinematics__msg__FKSolutionArray__Sequence
{
  robot_kinematics__msg__FKSolutionArray * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} robot_kinematics__msg__FKSolutionArray__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__STRUCT_H_
