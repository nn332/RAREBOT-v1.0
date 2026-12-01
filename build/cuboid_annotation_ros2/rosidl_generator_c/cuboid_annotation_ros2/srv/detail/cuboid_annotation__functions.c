// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"

// Include directives for member types
// Member `image_path`
#include "rosidl_runtime_c/string_functions.h"
// Member `camera_matrix`
// Member `dist_coeffs`
#include "rosidl_runtime_c/primitives_sequence_functions.h"

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg)
{
  if (!msg) {
    return false;
  }
  // image_path
  if (!rosidl_runtime_c__String__init(&msg->image_path)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(msg);
    return false;
  }
  // camera_matrix
  if (!rosidl_runtime_c__double__Sequence__init(&msg->camera_matrix, 0)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(msg);
    return false;
  }
  // dist_coeffs
  if (!rosidl_runtime_c__double__Sequence__init(&msg->dist_coeffs, 0)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(msg);
    return false;
  }
  // object_width
  // object_height
  // object_depth
  return true;
}

void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg)
{
  if (!msg) {
    return;
  }
  // image_path
  rosidl_runtime_c__String__fini(&msg->image_path);
  // camera_matrix
  rosidl_runtime_c__double__Sequence__fini(&msg->camera_matrix);
  // dist_coeffs
  rosidl_runtime_c__double__Sequence__fini(&msg->dist_coeffs);
  // object_width
  // object_height
  // object_depth
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Request * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Request * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // image_path
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->image_path), &(rhs->image_path)))
  {
    return false;
  }
  // camera_matrix
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->camera_matrix), &(rhs->camera_matrix)))
  {
    return false;
  }
  // dist_coeffs
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->dist_coeffs), &(rhs->dist_coeffs)))
  {
    return false;
  }
  // object_width
  if (lhs->object_width != rhs->object_width) {
    return false;
  }
  // object_height
  if (lhs->object_height != rhs->object_height) {
    return false;
  }
  // object_depth
  if (lhs->object_depth != rhs->object_depth) {
    return false;
  }
  return true;
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Request * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request * output)
{
  if (!input || !output) {
    return false;
  }
  // image_path
  if (!rosidl_runtime_c__String__copy(
      &(input->image_path), &(output->image_path)))
  {
    return false;
  }
  // camera_matrix
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->camera_matrix), &(output->camera_matrix)))
  {
    return false;
  }
  // dist_coeffs
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->dist_coeffs), &(output->dist_coeffs)))
  {
    return false;
  }
  // object_width
  output->object_width = input->object_width;
  // object_height
  output->object_height = input->object_height;
  // object_depth
  output->object_depth = input->object_depth;
  return true;
}

cuboid_annotation_ros2__srv__CuboidAnnotation_Request *
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg = (cuboid_annotation_ros2__srv__CuboidAnnotation_Request *)allocator.allocate(sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request));
  bool success = cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Request * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request * data = NULL;

  if (size) {
    data = (cuboid_annotation_ros2__srv__CuboidAnnotation_Request *)allocator.zero_allocate(size, sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(&data[i - 1]);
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
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array)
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
      cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(&array->data[i]);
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

cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence *
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array = (cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence *)allocator.allocate(sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Request__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Request__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Request);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cuboid_annotation_ros2__srv__CuboidAnnotation_Request * data =
      (cuboid_annotation_ros2__srv__CuboidAnnotation_Request *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Request__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cuboid_annotation_ros2__srv__CuboidAnnotation_Request__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Request__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}


// Include directives for member types
// Member `object_points`
// Member `rvec`
// Member `tvec`
// already included above
// #include "rosidl_runtime_c/primitives_sequence_functions.h"
// Member `message`
// already included above
// #include "rosidl_runtime_c/string_functions.h"

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg)
{
  if (!msg) {
    return false;
  }
  // object_points
  if (!rosidl_runtime_c__double__Sequence__init(&msg->object_points, 0)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(msg);
    return false;
  }
  // rvec
  if (!rosidl_runtime_c__double__Sequence__init(&msg->rvec, 0)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(msg);
    return false;
  }
  // tvec
  if (!rosidl_runtime_c__double__Sequence__init(&msg->tvec, 0)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(msg);
    return false;
  }
  // success
  // message
  if (!rosidl_runtime_c__String__init(&msg->message)) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(msg);
    return false;
  }
  return true;
}

void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg)
{
  if (!msg) {
    return;
  }
  // object_points
  rosidl_runtime_c__double__Sequence__fini(&msg->object_points);
  // rvec
  rosidl_runtime_c__double__Sequence__fini(&msg->rvec);
  // tvec
  rosidl_runtime_c__double__Sequence__fini(&msg->tvec);
  // success
  // message
  rosidl_runtime_c__String__fini(&msg->message);
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Response * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Response * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // object_points
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->object_points), &(rhs->object_points)))
  {
    return false;
  }
  // rvec
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->rvec), &(rhs->rvec)))
  {
    return false;
  }
  // tvec
  if (!rosidl_runtime_c__double__Sequence__are_equal(
      &(lhs->tvec), &(rhs->tvec)))
  {
    return false;
  }
  // success
  if (lhs->success != rhs->success) {
    return false;
  }
  // message
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->message), &(rhs->message)))
  {
    return false;
  }
  return true;
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Response * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response * output)
{
  if (!input || !output) {
    return false;
  }
  // object_points
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->object_points), &(output->object_points)))
  {
    return false;
  }
  // rvec
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->rvec), &(output->rvec)))
  {
    return false;
  }
  // tvec
  if (!rosidl_runtime_c__double__Sequence__copy(
      &(input->tvec), &(output->tvec)))
  {
    return false;
  }
  // success
  output->success = input->success;
  // message
  if (!rosidl_runtime_c__String__copy(
      &(input->message), &(output->message)))
  {
    return false;
  }
  return true;
}

cuboid_annotation_ros2__srv__CuboidAnnotation_Response *
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__create()
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg = (cuboid_annotation_ros2__srv__CuboidAnnotation_Response *)allocator.allocate(sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response));
  bool success = cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Response * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__init(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response * data = NULL;

  if (size) {
    data = (cuboid_annotation_ros2__srv__CuboidAnnotation_Response *)allocator.zero_allocate(size, sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(&data[i - 1]);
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
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__fini(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array)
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
      cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(&array->data[i]);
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

cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence *
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array = (cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence *)allocator.allocate(sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__destroy(cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__are_equal(const cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * lhs, const cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Response__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence__copy(
  const cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * input,
  cuboid_annotation_ros2__srv__CuboidAnnotation_Response__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    const size_t allocation_size =
      input->size * sizeof(cuboid_annotation_ros2__srv__CuboidAnnotation_Response);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    cuboid_annotation_ros2__srv__CuboidAnnotation_Response * data =
      (cuboid_annotation_ros2__srv__CuboidAnnotation_Response *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Response__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          cuboid_annotation_ros2__srv__CuboidAnnotation_Response__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!cuboid_annotation_ros2__srv__CuboidAnnotation_Response__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
