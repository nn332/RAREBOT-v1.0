// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__FUNCTIONS_H_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/visibility_control.h"
#include "robot_kinematics/msg/rosidl_generator_c__visibility_control.h"

#include "robot_kinematics/msg/detail/fk_solution_array__struct.h"

/// Initialize msg/FKSolutionArray message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * robot_kinematics__msg__FKSolutionArray
 * )) before or use
 * robot_kinematics__msg__FKSolutionArray__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
bool
robot_kinematics__msg__FKSolutionArray__init(robot_kinematics__msg__FKSolutionArray * msg);

/// Finalize msg/FKSolutionArray message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
void
robot_kinematics__msg__FKSolutionArray__fini(robot_kinematics__msg__FKSolutionArray * msg);

/// Create msg/FKSolutionArray message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * robot_kinematics__msg__FKSolutionArray__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
robot_kinematics__msg__FKSolutionArray *
robot_kinematics__msg__FKSolutionArray__create();

/// Destroy msg/FKSolutionArray message.
/**
 * It calls
 * robot_kinematics__msg__FKSolutionArray__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
void
robot_kinematics__msg__FKSolutionArray__destroy(robot_kinematics__msg__FKSolutionArray * msg);

/// Check for msg/FKSolutionArray message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
bool
robot_kinematics__msg__FKSolutionArray__are_equal(const robot_kinematics__msg__FKSolutionArray * lhs, const robot_kinematics__msg__FKSolutionArray * rhs);

/// Copy a msg/FKSolutionArray message.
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
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
bool
robot_kinematics__msg__FKSolutionArray__copy(
  const robot_kinematics__msg__FKSolutionArray * input,
  robot_kinematics__msg__FKSolutionArray * output);

/// Initialize array of msg/FKSolutionArray messages.
/**
 * It allocates the memory for the number of elements and calls
 * robot_kinematics__msg__FKSolutionArray__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
bool
robot_kinematics__msg__FKSolutionArray__Sequence__init(robot_kinematics__msg__FKSolutionArray__Sequence * array, size_t size);

/// Finalize array of msg/FKSolutionArray messages.
/**
 * It calls
 * robot_kinematics__msg__FKSolutionArray__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
void
robot_kinematics__msg__FKSolutionArray__Sequence__fini(robot_kinematics__msg__FKSolutionArray__Sequence * array);

/// Create array of msg/FKSolutionArray messages.
/**
 * It allocates the memory for the array and calls
 * robot_kinematics__msg__FKSolutionArray__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
robot_kinematics__msg__FKSolutionArray__Sequence *
robot_kinematics__msg__FKSolutionArray__Sequence__create(size_t size);

/// Destroy array of msg/FKSolutionArray messages.
/**
 * It calls
 * robot_kinematics__msg__FKSolutionArray__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
void
robot_kinematics__msg__FKSolutionArray__Sequence__destroy(robot_kinematics__msg__FKSolutionArray__Sequence * array);

/// Check for msg/FKSolutionArray message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
bool
robot_kinematics__msg__FKSolutionArray__Sequence__are_equal(const robot_kinematics__msg__FKSolutionArray__Sequence * lhs, const robot_kinematics__msg__FKSolutionArray__Sequence * rhs);

/// Copy an array of msg/FKSolutionArray messages.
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
ROSIDL_GENERATOR_C_PUBLIC_robot_kinematics
bool
robot_kinematics__msg__FKSolutionArray__Sequence__copy(
  const robot_kinematics__msg__FKSolutionArray__Sequence * input,
  robot_kinematics__msg__FKSolutionArray__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__FUNCTIONS_H_
