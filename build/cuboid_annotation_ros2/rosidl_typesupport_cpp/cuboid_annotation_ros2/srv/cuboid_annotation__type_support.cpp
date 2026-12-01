// generated from rosidl_typesupport_cpp/resource/idl__type_support.cpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#include "cstddef"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
#include "rosidl_typesupport_cpp/identifier.hpp"
#include "rosidl_typesupport_cpp/message_type_support.hpp"
#include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
#include "rosidl_typesupport_cpp/visibility_control.h"
#include "rosidl_typesupport_interface/macros.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _CuboidAnnotation_Request_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _CuboidAnnotation_Request_type_support_ids_t;

static const _CuboidAnnotation_Request_type_support_ids_t _CuboidAnnotation_Request_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _CuboidAnnotation_Request_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _CuboidAnnotation_Request_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _CuboidAnnotation_Request_type_support_symbol_names_t _CuboidAnnotation_Request_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)),
  }
};

typedef struct _CuboidAnnotation_Request_type_support_data_t
{
  void * data[2];
} _CuboidAnnotation_Request_type_support_data_t;

static _CuboidAnnotation_Request_type_support_data_t _CuboidAnnotation_Request_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _CuboidAnnotation_Request_message_typesupport_map = {
  2,
  "cuboid_annotation_ros2",
  &_CuboidAnnotation_Request_message_typesupport_ids.typesupport_identifier[0],
  &_CuboidAnnotation_Request_message_typesupport_symbol_names.symbol_name[0],
  &_CuboidAnnotation_Request_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t CuboidAnnotation_Request_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_CuboidAnnotation_Request_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>()
{
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_cpp::CuboidAnnotation_Request_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Request)() {
  return get_message_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
// already included above
// #include "rosidl_runtime_c/message_type_support_struct.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
// already included above
// #include "rosidl_typesupport_cpp/message_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _CuboidAnnotation_Response_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _CuboidAnnotation_Response_type_support_ids_t;

static const _CuboidAnnotation_Response_type_support_ids_t _CuboidAnnotation_Response_message_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _CuboidAnnotation_Response_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _CuboidAnnotation_Response_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _CuboidAnnotation_Response_type_support_symbol_names_t _CuboidAnnotation_Response_message_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)),
  }
};

typedef struct _CuboidAnnotation_Response_type_support_data_t
{
  void * data[2];
} _CuboidAnnotation_Response_type_support_data_t;

static _CuboidAnnotation_Response_type_support_data_t _CuboidAnnotation_Response_message_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _CuboidAnnotation_Response_message_typesupport_map = {
  2,
  "cuboid_annotation_ros2",
  &_CuboidAnnotation_Response_message_typesupport_ids.typesupport_identifier[0],
  &_CuboidAnnotation_Response_message_typesupport_symbol_names.symbol_name[0],
  &_CuboidAnnotation_Response_message_typesupport_data.data[0],
};

static const rosidl_message_type_support_t CuboidAnnotation_Response_message_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_CuboidAnnotation_Response_message_typesupport_map),
  ::rosidl_typesupport_cpp::get_message_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
get_message_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>()
{
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_cpp::CuboidAnnotation_Response_message_type_support_handle;
}

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_message_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__MESSAGE_SYMBOL_NAME(rosidl_typesupport_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation_Response)() {
  return get_message_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>();
}

#ifdef __cplusplus
}
#endif
}  // namespace rosidl_typesupport_cpp

// already included above
// #include "cstddef"
#include "rosidl_runtime_c/service_type_support_struct.h"
// already included above
// #include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
// already included above
// #include "rosidl_typesupport_cpp/identifier.hpp"
#include "rosidl_typesupport_cpp/service_type_support.hpp"
// already included above
// #include "rosidl_typesupport_c/type_support_map.h"
#include "rosidl_typesupport_cpp/service_type_support_dispatch.hpp"
// already included above
// #include "rosidl_typesupport_cpp/visibility_control.h"
// already included above
// #include "rosidl_typesupport_interface/macros.h"

namespace cuboid_annotation_ros2
{

namespace srv
{

namespace rosidl_typesupport_cpp
{

typedef struct _CuboidAnnotation_type_support_ids_t
{
  const char * typesupport_identifier[2];
} _CuboidAnnotation_type_support_ids_t;

static const _CuboidAnnotation_type_support_ids_t _CuboidAnnotation_service_typesupport_ids = {
  {
    "rosidl_typesupport_fastrtps_cpp",  // ::rosidl_typesupport_fastrtps_cpp::typesupport_identifier,
    "rosidl_typesupport_introspection_cpp",  // ::rosidl_typesupport_introspection_cpp::typesupport_identifier,
  }
};

typedef struct _CuboidAnnotation_type_support_symbol_names_t
{
  const char * symbol_name[2];
} _CuboidAnnotation_type_support_symbol_names_t;

#define STRINGIFY_(s) #s
#define STRINGIFY(s) STRINGIFY_(s)

static const _CuboidAnnotation_type_support_symbol_names_t _CuboidAnnotation_service_typesupport_symbol_names = {
  {
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_fastrtps_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation)),
    STRINGIFY(ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_introspection_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation)),
  }
};

typedef struct _CuboidAnnotation_type_support_data_t
{
  void * data[2];
} _CuboidAnnotation_type_support_data_t;

static _CuboidAnnotation_type_support_data_t _CuboidAnnotation_service_typesupport_data = {
  {
    0,  // will store the shared library later
    0,  // will store the shared library later
  }
};

static const type_support_map_t _CuboidAnnotation_service_typesupport_map = {
  2,
  "cuboid_annotation_ros2",
  &_CuboidAnnotation_service_typesupport_ids.typesupport_identifier[0],
  &_CuboidAnnotation_service_typesupport_symbol_names.symbol_name[0],
  &_CuboidAnnotation_service_typesupport_data.data[0],
};

static const rosidl_service_type_support_t CuboidAnnotation_service_type_support_handle = {
  ::rosidl_typesupport_cpp::typesupport_identifier,
  reinterpret_cast<const type_support_map_t *>(&_CuboidAnnotation_service_typesupport_map),
  ::rosidl_typesupport_cpp::get_service_typesupport_handle_function,
};

}  // namespace rosidl_typesupport_cpp

}  // namespace srv

}  // namespace cuboid_annotation_ros2

namespace rosidl_typesupport_cpp
{

template<>
ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
get_service_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation>()
{
  return &::cuboid_annotation_ros2::srv::rosidl_typesupport_cpp::CuboidAnnotation_service_type_support_handle;
}

}  // namespace rosidl_typesupport_cpp

#ifdef __cplusplus
extern "C"
{
#endif

ROSIDL_TYPESUPPORT_CPP_PUBLIC
const rosidl_service_type_support_t *
ROSIDL_TYPESUPPORT_INTERFACE__SERVICE_SYMBOL_NAME(rosidl_typesupport_cpp, cuboid_annotation_ros2, srv, CuboidAnnotation)() {
  return ::rosidl_typesupport_cpp::get_service_type_support_handle<cuboid_annotation_ros2::srv::CuboidAnnotation>();
}

#ifdef __cplusplus
}
#endif
