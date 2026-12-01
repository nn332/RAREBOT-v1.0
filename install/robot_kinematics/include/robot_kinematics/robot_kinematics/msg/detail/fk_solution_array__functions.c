// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice
#include "robot_kinematics/msg/detail/fk_solution_array__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `solutions`
#include "robot_kinematics/msg/detail/fk_solution__functions.h"

bool
robot_kinematics__msg__FKSolutionArray__init(robot_kinematics__msg__FKSolutionArray * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    robot_kinematics__msg__FKSolutionArray__fini(msg);
    return false;
  }
  // solutions
  if (!robot_kinematics__msg__FKSolution__Sequence__init(&msg->solutions, 0)) {
    robot_kinematics__msg__FKSolutionArray__fini(msg);
    return false;
  }
  return true;
}

void
robot_kinematics__msg__FKSolutionArray__fini(robot_kinematics__msg__FKSolutionArray * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // solutions
  robot_kinematics__msg__FKSolution__Sequence__fini(&msg->solutions);
}

bool
robot_kinematics__msg__FKSolutionArray__are_equal(const robot_kinematics__msg__FKSolutionArray * lhs, const robot_kinematics__msg__FKSolutionArray * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // solutions
  if (!robot_kinematics__msg__FKSolution__Sequence__are_equal(
      &(lhs->solutions), &(rhs->solutions)))
  {
    return false;
  }
  return true;
}

bool
robot_kinematics__msg__FKSolutionArray__copy(
  const robot_kinematics__msg__FKSolutionArray * input,
  robot_kinematics__msg__FKSolutionArray * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // solutions
  if (!robot_kinematics__msg__FKSolution__Sequence__copy(
      &(input->solutions), &(output->solutions)))
  {
    return false;
  }
  return true;
}

robot_kinematics__msg__FKSolutionArray *
robot_kinematics__msg__FKSolutionArray__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__msg__FKSolutionArray * msg = (robot_kinematics__msg__FKSolutionArray *)allocator.allocate(sizeof(robot_kinematics__msg__FKSolutionArray), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(robot_kinematics__msg__FKSolutionArray));
  bool success = robot_kinematics__msg__FKSolutionArray__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
robot_kinematics__msg__FKSolutionArray__destroy(robot_kinematics__msg__FKSolutionArray * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    robot_kinematics__msg__FKSolutionArray__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
robot_kinematics__msg__FKSolutionArray__Sequence__init(robot_kinematics__msg__FKSolutionArray__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__msg__FKSolutionArray * data = NULL;

  if (size) {
    data = (robot_kinematics__msg__FKSolutionArray *)allocator.zero_allocate(size, sizeof(robot_kinematics__msg__FKSolutionArray), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = robot_kinematics__msg__FKSolutionArray__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        robot_kinematics__msg__FKSolutionArray__fini(&data[i - 1]);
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
robot_kinematics__msg__FKSolutionArray__Sequence__fini(robot_kinematics__msg__FKSolutionArray__Sequence * array)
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
      robot_kinematics__msg__FKSolutionArray__fini(&array->data[i]);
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

robot_kinematics__msg__FKSolutionArray__Sequence *
robot_kinematics__msg__FKSolutionArray__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  robot_kinematics__msg__FKSolutionArray__Sequence * array = (robot_kinematics__msg__FKSolutionArray__Sequence *)allocator.allocate(sizeof(robot_kinematics__msg__FKSolutionArray__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = robot_kinematics__msg__FKSolutionArray__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
robot_kinematics__msg__FKSolutionArray__Sequence__destroy(robot_kinematics__msg__FKSolutionArray__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    robot_kinematics__msg__FKSolutionArray__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
robot_kinematics__msg__FKSolutionArray__Sequence__are_equal(const robot_kinematics__msg__FKSolutionArray__Sequence * lhs, const robot_kinematics__msg__FKSolutionArray__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!robot_kinematics__msg__FKSolutionArray__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
robot_kinematics__msg__FKSolutionArray__Sequence__copy(
  const robot_kinematics__msg__FKSolutionArray__Sequence * input,
  robot_kinematics__msg__FKSolutionArray__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(robot_kinematics__msg__FKSolutionArray);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    robot_kinematics__msg__FKSolutionArray * data =
      (robot_kinematics__msg__FKSolutionArray *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!robot_kinematics__msg__FKSolutionArray__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          robot_kinematics__msg__FKSolutionArray__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!robot_kinematics__msg__FKSolutionArray__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
