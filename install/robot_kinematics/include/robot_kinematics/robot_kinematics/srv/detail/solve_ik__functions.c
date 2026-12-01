// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from robot_kinematics:srv/SolveIK.idl
// generated code does not contain a copyright notice
#include "robot_kinematics/srv/detail/solve_ik__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

// Include directives for member types
// Member `target_pose`
#include "geometry_msgs/msg/detail/pose__functions.h"
// Member `joint_names`
#include "rosidl_runtime_c/string_functions.h"
// Member `seed_state`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
robot_kinematics__srv__SolveIK_Request__init(robot_kinematics__srv__SolveIK_Request * msg)
{
  if (!msg) {
    return false;
  }
  // target_pose
  if (!geometry_msgs__msg__Pose__init(&msg->target_pose)) {
    robot_kinematics__srv__SolveIK_Request__fini(msg);
    return false;
  }
  // joint_names
  if (!rosidl_runtime_c__String__Sequence__init(&msg->joint_names, 0)) {
    robot_kinematics__srv__SolveIK_Request__fini(msg);
    return false;
  }
  // seed_state
  if (!rosidl_runtime_c__double__Sequence__init(&msg->seed_state, 0)) {
    robot_kinematics__srv__SolveIK_Request__fini(msg);
    return false;
  }
  return true;
}

void
robot_kinematics__srv__SolveIK_Request__fini(robot_kinematics__srv__SolveIK_Request * msg)
{
  if (!msg) {
    return;
  }
  // target_pose
  geometry_msgs__msg__Pose__fini(&msg->target_pose);
  // joint_names
  rosidl_runtime_c__String__Sequence__fini(&msg->joint_names);
  // seed_state
  rosidl_runtime_c__double__Sequence__fini(&msg->seed_state);
}

bool
robot_kinematics__srv__SolveIK_Request__are_equal(const robot_kinematics__srv__SolveIK_Request * lhs, const robot_kinematics__srv__SolveIK_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // target_pose
  if (!geometry_msgs__msg__Pose__are_equal(
      &(lhs->target_pose), &(rhs->target_pose)))
  {
    return false;
  }
  // joint_names
  if (!rosidl_runtime_c__String__Sequence__are_equal(
      &(lhs->joint_names), &(rhs->joint_names)))
  {
    return false;
  }
  // seed_state
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->seed_state), &(rhs->seed_state)))
  {
    return false;
  }
  return true;
}

bool
robot_kinematics__srv__SolveIK_Request__copy(
  const robot_kinematics__srv__SolveIK_Request * input,
  robot_kinematics__srv__SolveIK_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // target_pose
  if (!geometry_msgs__msg__Pose__copy(
      &(input->target_pose), &(output->target_pose)))
  {
    return false;
  }
  // joint_names
  if (!rosidl_runtime_c__String__Sequence__copy(
      &(input->joint_names), &(output->joint_names)))
  {
    return false;
  }
  // seed_state
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->seed_state), &(output->seed_state)))
  {
    return false;
  }
  return true;
}

robot_kinematics__srv__SolveIK_Request *
robot_kinematics__srv__SolveIK_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__srv__SolveIK_Request * msg = (robot_kinematics__srv__SolveIK_Request *)allocator.allocate(sizeof(robot_kinematics__srv__SolveIK_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(robot_kinematics__srv__SolveIK_Request));
  bool success = robot_kinematics__srv__SolveIK_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
robot_kinematics__srv__SolveIK_Request__destroy(robot_kinematics__srv__SolveIK_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    robot_kinematics__srv__SolveIK_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
robot_kinematics__srv__SolveIK_Request__Sequence__init(robot_kinematics__srv__SolveIK_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__srv__SolveIK_Request * data = NULL;

  if (size) {
    data = (robot_kinematics__srv__SolveIK_Request *)allocator.zero_allocate(size, sizeof(robot_kinematics__srv__SolveIK_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = robot_kinematics__srv__SolveIK_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        robot_kinematics__srv__SolveIK_Request__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
robot_kinematics__srv__SolveIK_Request__Sequence__fini(robot_kinematics__srv__SolveIK_Request__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      robot_kinematics__srv__SolveIK_Request__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

robot_kinematics__srv__SolveIK_Request__Sequence *
robot_kinematics__srv__SolveIK_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__srv__SolveIK_Request__Sequence * array = (robot_kinematics__srv__SolveIK_Request__Sequence *)allocator.allocate(sizeof(robot_kinematics__srv__SolveIK_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = robot_kinematics__srv__SolveIK_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
robot_kinematics__srv__SolveIK_Request__Sequence__destroy(robot_kinematics__srv__SolveIK_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    robot_kinematics__srv__SolveIK_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
robot_kinematics__srv__SolveIK_Request__Sequence__are_equal(const robot_kinematics__srv__SolveIK_Request__Sequence * lhs, const robot_kinematics__srv__SolveIK_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!robot_kinematics__srv__SolveIK_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
robot_kinematics__srv__SolveIK_Request__Sequence__copy(
  const robot_kinematics__srv__SolveIK_Request__Sequence * input,
  robot_kinematics__srv__SolveIK_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(robot_kinematics__srv__SolveIK_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    robot_kinematics__srv__SolveIK_Request * data =
      (robot_kinematics__srv__SolveIK_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!robot_kinematics__srv__SolveIK_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          robot_kinematics__srv__SolveIK_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!robot_kinematics__srv__SolveIK_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `solution`
// already included above
// #include "rosidl_runtime_c/primitives_sequence_functions.h"
// Member `error_msg`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

bool
robot_kinematics__srv__SolveIK_Response__init(robot_kinematics__srv__SolveIK_Response * msg)
{
  if (!msg) {
    return false;
  }
  // solution
  if (!rosidl_runtime_c__double__Sequence__init(&msg->solution, 0)) {
    robot_kinematics__srv__SolveIK_Response__fini(msg);
    return false;
  }
  // error_code
  // error_msg
  if (!rosidl_runtime_c__String__init(&msg->error_msg)) {
    robot_kinematics__srv__SolveIK_Response__fini(msg);
    return false;
  }
  return true;
}

void
robot_kinematics__srv__SolveIK_Response__fini(robot_kinematics__srv__SolveIK_Response * msg)
{
  if (!msg) {
    return;
  }
  // solution
  rosidl_runtime_c__double__Sequence__fini(&msg->solution);
  // error_code
  // error_msg
  rosidl_runtime_c__String__fini(&msg->error_msg);
}

bool
robot_kinematics__srv__SolveIK_Response__are_equal(const robot_kinematics__srv__SolveIK_Response * lhs, const robot_kinematics__srv__SolveIK_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // solution
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->solution), &(rhs->solution)))
  {
    return false;
  }
  // error_code
  if (lhs->error_code != rhs->error_code) {
    return false;
  }
  // error_msg
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->error_msg), &(rhs->error_msg)))
  {
    return false;
  }
  return true;
}

bool
robot_kinematics__srv__SolveIK_Response__copy(
  const robot_kinematics__srv__SolveIK_Response * input,
  robot_kinematics__srv__SolveIK_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // solution
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->solution), &(output->solution)))
  {
    return false;
  }
  // error_code
  output->error_code = input->error_code;
  // error_msg
  if (!rosidl_runtime_c__String__copy(
      &(input->error_msg), &(output->error_msg)))
  {
    return false;
  }
  return true;
}

robot_kinematics__srv__SolveIK_Response *
robot_kinematics__srv__SolveIK_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__srv__SolveIK_Response * msg = (robot_kinematics__srv__SolveIK_Response *)allocator.allocate(sizeof(robot_kinematics__srv__SolveIK_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(robot_kinematics__srv__SolveIK_Response));
  bool success = robot_kinematics__srv__SolveIK_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
robot_kinematics__srv__SolveIK_Response__destroy(robot_kinematics__srv__SolveIK_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    robot_kinematics__srv__SolveIK_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
robot_kinematics__srv__SolveIK_Response__Sequence__init(robot_kinematics__srv__SolveIK_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__srv__SolveIK_Response * data = NULL;

  if (size) {
    data = (robot_kinematics__srv__SolveIK_Response *)allocator.zero_allocate(size, sizeof(robot_kinematics__srv__SolveIK_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = robot_kinematics__srv__SolveIK_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        robot_kinematics__srv__SolveIK_Response__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
robot_kinematics__srv__SolveIK_Response__Sequence__fini(robot_kinematics__srv__SolveIK_Response__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      robot_kinematics__srv__SolveIK_Response__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

robot_kinematics__srv__SolveIK_Response__Sequence *
robot_kinematics__srv__SolveIK_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__srv__SolveIK_Response__Sequence * array = (robot_kinematics__srv__SolveIK_Response__Sequence *)allocator.allocate(sizeof(robot_kinematics__srv__SolveIK_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = robot_kinematics__srv__SolveIK_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
robot_kinematics__srv__SolveIK_Response__Sequence__destroy(robot_kinematics__srv__SolveIK_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    robot_kinematics__srv__SolveIK_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
robot_kinematics__srv__SolveIK_Response__Sequence__are_equal(const robot_kinematics__srv__SolveIK_Response__Sequence * lhs, const robot_kinematics__srv__SolveIK_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!robot_kinematics__srv__SolveIK_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
robot_kinematics__srv__SolveIK_Response__Sequence__copy(
  const robot_kinematics__srv__SolveIK_Response__Sequence * input,
  robot_kinematics__srv__SolveIK_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(robot_kinematics__srv__SolveIK_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    robot_kinematics__srv__SolveIK_Response * data =
      (robot_kinematics__srv__SolveIK_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!robot_kinematics__srv__SolveIK_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          robot_kinematics__srv__SolveIK_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!robot_kinematics__srv__SolveIK_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
