// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#ifndef CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__FUNCTIONS_H_
#define CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "cuboid_annotation_ros2/msg/rosidl_generator_c__visibility_control.h"

#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.h"

/// Initialize srv/CuboidAnnotation message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request
 * )) before or use
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg);

/// Finalize srv/CuboidAnnotation message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg);

/// Create srv/CuboidAnnotation message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
cuboid_annotation_ros2__srv__CuboidAnnotation_Request *
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__create();

/// Destroy srv/CuboidAnnotation message.
/**
 * It calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg);

/// Check for srv/CuboidAnnotation message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Request * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Request * rhs);

/// Copy a srv/CuboidAnnotation message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Request * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request * output);

/// Initialize array of srv/CuboidAnnotation messages.
/**
 * It allocates the memory for the number of elements and calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array, size_t size);

/// Finalize array of srv/CuboidAnnotation messages.
/**
 * It calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array);

/// Create array of srv/CuboidAnnotation messages.
/**
 * It allocates the memory for the array and calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence *
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__create(size_t size);

/// Destroy array of srv/CuboidAnnotation messages.
/**
 * It calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array);

/// Check for srv/CuboidAnnotation message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * rhs);

/// Copy an array of srv/CuboidAnnotation messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * output);

/// Initialize srv/CuboidAnnotation message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response
 * )) before or use
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg);

/// Finalize srv/CuboidAnnotation message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg);

/// Create srv/CuboidAnnotation message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
cuboid_annotation_ros2__srv__CuboidAnnotation_Response *
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__create();

/// Destroy srv/CuboidAnnotation message.
/**
 * It calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg);

/// Check for srv/CuboidAnnotation message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Response * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Response * rhs);

/// Copy a srv/CuboidAnnotation message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Response * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response * output);

/// Initialize array of srv/CuboidAnnotation messages.
/**
 * It allocates the memory for the number of elements and calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array, size_t size);

/// Finalize array of srv/CuboidAnnotation messages.
/**
 * It calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array);

/// Create array of srv/CuboidAnnotation messages.
/**
 * It allocates the memory for the array and calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence *
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__create(size_t size);

/// Destroy array of srv/CuboidAnnotation messages.
/**
 * It calls
 * cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array);

/// Check for srv/CuboidAnnotation message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * rhs);

/// Copy an array of srv/CuboidAnnotation messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_cuboid_annotation_ros2
bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__FUNCTIONS_H_
