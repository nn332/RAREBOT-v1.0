// generated from rosidl_typesupport_fastrtps_c/resource/idl__type_support_c.cpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__rosidl_typesupport_fastrtps_c.h"


#include <cassert>
#include <limits>
#include <string>
#include "rosidl_typesupport_fastrtps_c/identifier.h"
#include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
#include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
#include "cuboid_annotation_ros2/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__functions.h"
#include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

#include "rosidl_runtime_c/primitives_sequence.h"  // camera_matrix, dist_coeffs
#include "rosidl_runtime_c/primitives_sequence_functions.h"  // camera_matrix, dist_coeffs
#include "rosidl_runtime_c/string.h"  // image_path
#include "rosidl_runtime_c/string_functions.h"  // image_path

// forward declare type support functions


using _CuboidAnnotation_Request__ros_msg_type = cuboid_annotation_ros2__srv__CuboidAnnotation_Request;

static bool _CuboidAnnotation_Request__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _CuboidAnnotation_Request__ros_msg_type * ros_message = static_cast<const _CuboidAnnotation_Request__ros_msg_type *>(untyped_ros_message);
  // Field name: image_path
  {
    const rosidl_runtime_c__String * str = &ros_message->image_path;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  // Field name: camera_matrix
  {
    size_t size = ros_message->camera_matrix.size;
    auto array_ptr = ros_message->camera_matrix.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: dist_coeffs
  {
    size_t size = ros_message->dist_coeffs.size;
    auto array_ptr = ros_message->dist_coeffs.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: object_width
  {
    cdr << ros_message->object_width;
  }

  // Field name: object_height
  {
    cdr << ros_message->object_height;
  }

  // Field name: object_depth
  {
    cdr << ros_message->object_depth;
  }

  return true;
}

static bool _CuboidAnnotation_Request__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _CuboidAnnotation_Request__ros_msg_type * ros_message = static_cast<_CuboidAnnotation_Request__ros_msg_type *>(untyped_ros_message);
  // Field name: image_path
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->image_path.data) {
      rosidl_runtime_c__String__init(&ros_message->image_path);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->image_path,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'image_path'\n");
      return false;
    }
  }

  // Field name: camera_matrix
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->camera_matrix.data) {
      rosidl_runtime_c__double__Sequence__fini(&ros_message->camera_matrix);
    }
    if (!rosidl_runtime_c__double__Sequence__init(&ros_message->camera_matrix, size)) {
      fprintf(stderr, "failed to create array for field 'camera_matrix'");
      return false;
    }
    auto array_ptr = ros_message->camera_matrix.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: dist_coeffs
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->dist_coeffs.data) {
      rosidl_runtime_c__double__Sequence__fini(&ros_message->dist_coeffs);
    }
    if (!rosidl_runtime_c__double__Sequence__init(&ros_message->dist_coeffs, size)) {
      fprintf(stderr, "failed to create array for field 'dist_coeffs'");
      return false;
    }
    auto array_ptr = ros_message->dist_coeffs.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: object_width
  {
    cdr >> ros_message->object_width;
  }

  // Field name: object_height
  {
    cdr >> ros_message->object_height;
  }

  // Field name: object_depth
  {
    cdr >> ros_message->object_depth;
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_cuboid_annotation_ros2
size_t get_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Request(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _CuboidAnnotation_Request__ros_msg_type * ros_message = static_cast<const _CuboidAnnotation_Request__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name image_path
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->image_path.size + 1);
  // field.name camera_matrix
  {
    size_t array_size = ros_message->camera_matrix.size;
    auto array_ptr = ros_message->camera_matrix.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name dist_coeffs
  {
    size_t array_size = ros_message->dist_coeffs.size;
    auto array_ptr = ros_message->dist_coeffs.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name object_width
  {
    size_t item_size = sizeof(ros_message->object_width);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name object_height
  {
    size_t item_size = sizeof(ros_message->object_height);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name object_depth
  {
    size_t item_size = sizeof(ros_message->object_depth);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }

  return current_alignment - initial_alignment;
}

static uint32_t _CuboidAnnotation_Request__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Request(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_cuboid_annotation_ros2
size_t max_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Request(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // member: image_path
  {
    size_t array_size = 1;

    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }
  // member: camera_matrix
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: dist_coeffs
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: object_width
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: object_height
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: object_depth
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = cuboid_annotation_ros2__srv__CuboidAnnotation_Request;
    is_plain =
      (
      offsetof(DataType, object_depth) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _CuboidAnnotation_Request__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Request(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_CuboidAnnotation_Request = {
  "cuboid_annotation_ros2::srv",
  "CuboidAnnotation_Request",
  _CuboidAnnotation_Request__cdr_serialize,
  _CuboidAnnotation_Request__cdr_deserialize,
  _CuboidAnnotation_Request__get_serialized_size,
  _CuboidAnnotation_Request__max_serialized_size
};

static rosidl_message_type_support_t _CuboidAnnotation_Request__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_CuboidAnnotation_Request,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)() {
  return &_CuboidAnnotation_Request__type_support;
}

#if defined(__cplusplus)
}
#endif

// already included above
// #include <cassert>
// already included above
// #include <limits>
// already included above
// #include <string>
// already included above
// #include "rosidl_typesupport_fastrtps_c/identifier.h"
// already included above
// #include "rosidl_typesupport_fastrtps_c/wstring_conversion.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_cpp/message_type_support.h"
// already included above
// #include "cuboid_annotation_ros2/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__functions.h"
// already included above
// #include "fastcdr/Cdr.h"

#ifndef _WIN32
# pragma GCC diagnostic push
# pragma GCC diagnostic ignored "-Wunused-parameter"
# ifdef __clang__
#  pragma clang diagnostic ignored "-Wdeprecated-register"
#  pragma clang diagnostic ignored "-Wreturn-type-c-linkage"
# endif
#endif
#ifndef _WIN32
# pragma GCC diagnostic pop
#endif

// includes and forward declarations of message dependencies and their conversion functions

#if defined(__cplusplus)
extern "C"
{
#endif

// already included above
// #include "rosidl_runtime_c/primitives_sequence.h"  // object_points, rvec, tvec
// already included above
// #include "rosidl_runtime_c/primitives_sequence_functions.h"  // object_points, rvec, tvec
// already included above
// #include "rosidl_runtime_c/string.h"  // message
// already included above
// #include "rosidl_runtime_c/string_functions.h"  // message

// forward declare type support functions


using _CuboidAnnotation_Response__ros_msg_type = cuboid_annotation_ros2__srv__CuboidAnnotation_Response;

static bool _CuboidAnnotation_Response__cdr_serialize(
  const void * untyped_ros_message,
  eprosima::fastcdr::Cdr & cdr)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  const _CuboidAnnotation_Response__ros_msg_type * ros_message = static_cast<const _CuboidAnnotation_Response__ros_msg_type *>(untyped_ros_message);
  // Field name: object_points
  {
    size_t size = ros_message->object_points.size;
    auto array_ptr = ros_message->object_points.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: rvec
  {
    size_t size = ros_message->rvec.size;
    auto array_ptr = ros_message->rvec.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: tvec
  {
    size_t size = ros_message->tvec.size;
    auto array_ptr = ros_message->tvec.data;
    cdr << static_cast<uint32_t>(size);
    cdr.serializeArray(array_ptr, size);
  }

  // Field name: success
  {
    cdr << (ros_message->success ? true : false);
  }

  // Field name: message
  {
    const rosidl_runtime_c__String * str = &ros_message->message;
    if (str->capacity == 0 || str->capacity <= str->size) {
      fprintf(stderr, "string capacity not greater than size\n");
      return false;
    }
    if (str->data[str->size] != '\0') {
      fprintf(stderr, "string not null-terminated\n");
      return false;
    }
    cdr << str->data;
  }

  return true;
}

static bool _CuboidAnnotation_Response__cdr_deserialize(
  eprosima::fastcdr::Cdr & cdr,
  void * untyped_ros_message)
{
  if (!untyped_ros_message) {
    fprintf(stderr, "ros message handle is null\n");
    return false;
  }
  _CuboidAnnotation_Response__ros_msg_type * ros_message = static_cast<_CuboidAnnotation_Response__ros_msg_type *>(untyped_ros_message);
  // Field name: object_points
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->object_points.data) {
      rosidl_runtime_c__double__Sequence__fini(&ros_message->object_points);
    }
    if (!rosidl_runtime_c__double__Sequence__init(&ros_message->object_points, size)) {
      fprintf(stderr, "failed to create array for field 'object_points'");
      return false;
    }
    auto array_ptr = ros_message->object_points.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: rvec
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->rvec.data) {
      rosidl_runtime_c__double__Sequence__fini(&ros_message->rvec);
    }
    if (!rosidl_runtime_c__double__Sequence__init(&ros_message->rvec, size)) {
      fprintf(stderr, "failed to create array for field 'rvec'");
      return false;
    }
    auto array_ptr = ros_message->rvec.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: tvec
  {
    uint32_t cdrSize;
    cdr >> cdrSize;
    size_t size = static_cast<size_t>(cdrSize);

    // Check there are at least 'size' remaining bytes in the CDR stream before resizing
    auto old_state = cdr.getState();
    bool correct_size = cdr.jump(size);
    cdr.setState(old_state);
    if (!correct_size) {
      fprintf(stderr, "sequence size exceeds remaining buffer\n");
      return false;
    }

    if (ros_message->tvec.data) {
      rosidl_runtime_c__double__Sequence__fini(&ros_message->tvec);
    }
    if (!rosidl_runtime_c__double__Sequence__init(&ros_message->tvec, size)) {
      fprintf(stderr, "failed to create array for field 'tvec'");
      return false;
    }
    auto array_ptr = ros_message->tvec.data;
    cdr.deserializeArray(array_ptr, size);
  }

  // Field name: success
  {
    uint8_t tmp;
    cdr >> tmp;
    ros_message->success = tmp ? true : false;
  }

  // Field name: message
  {
    std::string tmp;
    cdr >> tmp;
    if (!ros_message->message.data) {
      rosidl_runtime_c__String__init(&ros_message->message);
    }
    bool succeeded = rosidl_runtime_c__String__assign(
      &ros_message->message,
      tmp.c_str());
    if (!succeeded) {
      fprintf(stderr, "failed to assign string into field 'message'\n");
      return false;
    }
  }

  return true;
}  // NOLINT(readability/fn_size)

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_cuboid_annotation_ros2
size_t get_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Response(
  const void * untyped_ros_message,
  size_t current_alignment)
{
  const _CuboidAnnotation_Response__ros_msg_type * ros_message = static_cast<const _CuboidAnnotation_Response__ros_msg_type *>(untyped_ros_message);
  (void)ros_message;
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  (void)padding;
  (void)wchar_size;

  // field.name object_points
  {
    size_t array_size = ros_message->object_points.size;
    auto array_ptr = ros_message->object_points.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name rvec
  {
    size_t array_size = ros_message->rvec.size;
    auto array_ptr = ros_message->rvec.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name tvec
  {
    size_t array_size = ros_message->tvec.size;
    auto array_ptr = ros_message->tvec.data;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);
    (void)array_ptr;
    size_t item_size = sizeof(array_ptr[0]);
    current_alignment += array_size * item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name success
  {
    size_t item_size = sizeof(ros_message->success);
    current_alignment += item_size +
      eprosima::fastcdr::Cdr::alignment(current_alignment, item_size);
  }
  // field.name message
  current_alignment += padding +
    eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
    (ros_message->message.size + 1);

  return current_alignment - initial_alignment;
}

static uint32_t _CuboidAnnotation_Response__get_serialized_size(const void * untyped_ros_message)
{
  return static_cast<uint32_t>(
    get_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Response(
      untyped_ros_message, 0));
}

ROSIDL_TYPESUPPORT_FASTRTPS_C_PUBLIC_cuboid_annotation_ros2
size_t max_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Response(
  bool & full_bounded,
  bool & is_plain,
  size_t current_alignment)
{
  size_t initial_alignment = current_alignment;

  const size_t padding = 4;
  const size_t wchar_size = 4;
  size_t last_member_size = 0;
  (void)last_member_size;
  (void)padding;
  (void)wchar_size;

  full_bounded = true;
  is_plain = true;

  // member: object_points
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: rvec
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: tvec
  {
    size_t array_size = 0;
    full_bounded = false;
    is_plain = false;
    current_alignment += padding +
      eprosima::fastcdr::Cdr::alignment(current_alignment, padding);

    last_member_size = array_size * sizeof(uint64_t);
    current_alignment += array_size * sizeof(uint64_t) +
      eprosima::fastcdr::Cdr::alignment(current_alignment, sizeof(uint64_t));
  }
  // member: success
  {
    size_t array_size = 1;

    last_member_size = array_size * sizeof(uint8_t);
    current_alignment += array_size * sizeof(uint8_t);
  }
  // member: message
  {
    size_t array_size = 1;

    full_bounded = false;
    is_plain = false;
    for (size_t index = 0; index < array_size; ++index) {
      current_alignment += padding +
        eprosima::fastcdr::Cdr::alignment(current_alignment, padding) +
        1;
    }
  }

  size_t ret_val = current_alignment - initial_alignment;
  if (is_plain) {
    // All members are plain, and type is not empty.
    // We still need to check that the in-memory alignment
    // is the same as the CDR mandated alignment.
    using DataType = cuboid_annotation_ros2__srv__CuboidAnnotation_Response;
    is_plain =
      (
      offsetof(DataType, message) +
      last_member_size
      ) == ret_val;
  }

  return ret_val;
}

static size_t _CuboidAnnotation_Response__max_serialized_size(char & bounds_info)
{
  bool full_bounded;
  bool is_plain;
  size_t ret_val;

  ret_val = max_serialized_size_cuboid_annotation_ros2__srv__CuboidAnnotation_Response(
    full_bounded, is_plain, 0);

  bounds_info =
    is_plain ? ROSIDL_TYPESUPPORT_FASTRTPS_PLAIN_TYPE :
    full_bounded ? ROSIDL_TYPESUPPORT_FASTRTPS_BOUNDED_TYPE : ROSIDL_TYPESUPPORT_FASTRTPS_UNBOUNDED_TYPE;
  return ret_val;
}


static message_type_support_callbacks_t __callbacks_CuboidAnnotation_Response = {
  "cuboid_annotation_ros2::srv",
  "CuboidAnnotation_Response",
  _CuboidAnnotation_Response__cdr_serialize,
  _CuboidAnnotation_Response__cdr_deserialize,
  _CuboidAnnotation_Response__get_serialized_size,
  _CuboidAnnotation_Response__max_serialized_size
};

static rosidl_message_type_support_t _CuboidAnnotation_Response__type_support = {
  rosidl_typesupport_fastrtps_c__identifier,
  &__callbacks_CuboidAnnotation_Response,
  get_message_typesupport_handle_function,
};

const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)() {
  return &_CuboidAnnotation_Response__type_support;
}

#if defined(__cplusplus)
}
#endif

#include "rosidl_typesupport_fastrtps_cpp/service_type_support.h"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_fastrtps_c/identifier.h"
// already included above
// #include "cuboid_annotation_ros2/msg/rosidl_typesupport_fastrtps_c__visibility_control.h"
#include "cuboid_annotation_ros2/srv/cuboid_annotation.h"

#if defined(__cplusplus)
extern "C"
{
#endif

static service_type_support_callbacks_t CuboidAnnotation__callbacks = {
  "cuboid_annotation_ros2::srv",
  "CuboidAnnotation",
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)(),
  ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)(),
};

static rosidl_service_type_support_t CuboidAnnotation__handle = {
  rosidl_typesupport_fastrtps_c__identifier,
  &CuboidAnnotation__callbacks,
  get_service_typesupport_handle_function,
};

const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_c, cuboid_annotation_ros2, srv, CuboidAnnotation)() {
  return &CuboidAnnotation__handle;
}

#if defined(__cplusplus)
}
#endif
