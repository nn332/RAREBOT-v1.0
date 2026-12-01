// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from robot_kinematics:msg/FKSolution.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__STRUCT_H_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'pose'
#include "geometry_msgs/msg/detail/pose__struct.h"

/// Struct defined in msg/FKSolution in the package robot_kinematics.
typedef struct robot_kinematics__msg__FKSolution
{
  double joint_angles[6];
  geometry_msgs__msg__Pose pose;
} robot_kinematics__msg__FKSolution;

// Struct for a sequence of robot_kinematics__msg__FKSolution.
typedef struct robot_kinematics__msg__FKSolution__Sequence
{
  robot_kinematics__msg__FKSolution * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} robot_kinematics__msg__FKSolution__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__STRUCT_H_
