// NOLINT: This file starts with a BOM since it contain non-ASCII characters
// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#ifndef CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__STRUCT_H_
#define CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>


// Constants defined in the message

// Include directives for member types
// Member 'image_path'
#include "rosidl_runtime_c/string.h"
// Member 'camera_matrix'
// Member 'dist_coeffs'
#include "rosidl_runtime_c/primitives_sequence.h"

/// Struct defined in srv/CuboidAnnotation in the package cuboid_annotation_ros2.
typedef struct cuboid_annotation_ros2__srv__CuboidAnnotation_Request
{
  rosidl_runtime_c__String image_path;
  /// 9个元素 (3x3)
  rosidl_runtime_c__double__Sequence camera_matrix;
  /// 5个元素
  rosidl_runtime_c__double__Sequence dist_coeffs;
  /// 单位: 米
  double object_width;
  /// 单位: 米
  double object_height;
  /// 单位: 米
  double object_depth;
} cuboid_annotation_ros2__srv__CuboidAnnotation_Request;

// Struct for a sequence of cuboid_annotation_ros2__srv__CuboidAnnotation_Request.
typedef struct cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence
{
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence;


// Constants defined in the message

// Include directives for member types
// Member 'object_points'
// Member 'rvec'
// Member 'tvec'
// already included above
// #include "rosidl_runtime_c/primitives_sequence.h"
// Member 'message'
// already included above
// #include "rosidl_runtime_c/string.h"

/// Struct defined in srv/CuboidAnnotation in the package cuboid_annotation_ros2.
typedef struct cuboid_annotation_ros2__srv__CuboidAnnotation_Response
{
  /// 24个浮点数 (8个点 * XYZ)
  rosidl_runtime_c__double__Sequence object_points;
  /// 3个浮点数 (旋转向量)
  rosidl_runtime_c__double__Sequence rvec;
  /// 3个浮点数 (平移向量)
  rosidl_runtime_c__double__Sequence tvec;
  bool success;
  rosidl_runtime_c__String message;
} cuboid_annotation_ros2__srv__CuboidAnnotation_Response;

// Struct for a sequence of cuboid_annotation_ros2__srv__CuboidAnnotation_Response.
typedef struct cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence
{
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__STRUCT_H_
