// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from robot_kinematics:srv/SolveIK.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__STRUCT_H_
#define ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'target_pose'
#include "geometry_msgs/msg/detail/pose__struct.h"
// Member 'joint_names'
#include "rosidl_runtime_c/string.h"
// Member 'seed_state'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in srv/SolveIK in the package robot_kinematics.
typedef struct robot_kinematics__srv__SolveIK_Request
{
  /// 目标位姿
  geometry_msgs__msg__Pose target_pose;
  /// 关节名称列表
  rosidl_runtime_c__String__Sequence joint_names;
  /// 初始关节状态
  rosidl_runtime_c__double__Sequence seed_state;
} robot_kinematics__srv__SolveIK_Request;

// Struct for a sequence of robot_kinematics__srv__SolveIK_Request.
typedef struct robot_kinematics__srv__SolveIK_Request__Sequence
{
  robot_kinematics__srv__SolveIK_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} robot_kinematics__srv__SolveIK_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'solution'
// already included above
// #include "rosidl_runtime_c/primitives_sequence.h"
// Member 'error_msg'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/SolveIK in the package robot_kinematics.
typedef struct robot_kinematics__srv__SolveIK_Response
{
  /// 求解结果
  rosidl_runtime_c__double__Sequence solution;
  /// 错误码 (0=成功)
  int32_t error_code;
  /// 错误信息
  rosidl_runtime_c__String error_msg;
} robot_kinematics__srv__SolveIK_Response;

// Struct for a sequence of robot_kinematics__srv__SolveIK_Response.
typedef struct robot_kinematics__srv__SolveIK_Response__Sequence
{
  robot_kinematics__srv__SolveIK_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} robot_kinematics__srv__SolveIK_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__STRUCT_H_
