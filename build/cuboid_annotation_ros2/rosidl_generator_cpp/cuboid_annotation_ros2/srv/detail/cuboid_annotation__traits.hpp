// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#ifndef CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__TRAITS_HPP_
#define CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

namespace cuboid_annotation_ros2
{

namespace srv
{

inline void to_flow_style_yaml(
  const CuboidAnnotation_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: image_path
  {
    out << "image_path: ";
    rosidl_generator_traits::value_to_yaml(msg.image_path, out);
    out << ", ";
  }

  // member: camera_matrix
  {
    if (msg.camera_matrix.size() == 0) {
      out << "camera_matrix: []";
    } else {
      out << "camera_matrix: [";
      size_t pending_items = msg.camera_matrix.size();
      for (auto item : msg.camera_matrix) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: dist_coeffs
  {
    if (msg.dist_coeffs.size() == 0) {
      out << "dist_coeffs: []";
    } else {
      out << "dist_coeffs: [";
      size_t pending_items = msg.dist_coeffs.size();
      for (auto item : msg.dist_coeffs) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: object_width
  {
    out << "object_width: ";
    rosidl_generator_traits::value_to_yaml(msg.object_width, out);
    out << ", ";
  }

  // member: object_height
  {
    out << "object_height: ";
    rosidl_generator_traits::value_to_yaml(msg.object_height, out);
    out << ", ";
  }

  // member: object_depth
  {
    out << "object_depth: ";
    rosidl_generator_traits::value_to_yaml(msg.object_depth, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const CuboidAnnotation_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: image_path
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "image_path: ";
    rosidl_generator_traits::value_to_yaml(msg.image_path, out);
    out << "\n";
  }

  // member: camera_matrix
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.camera_matrix.size() == 0) {
      out << "camera_matrix: []\n";
    } else {
      out << "camera_matrix:\n";
      for (auto item : msg.camera_matrix) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: dist_coeffs
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.dist_coeffs.size() == 0) {
      out << "dist_coeffs: []\n";
    } else {
      out << "dist_coeffs:\n";
      for (auto item : msg.dist_coeffs) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: object_width
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "object_width: ";
    rosidl_generator_traits::value_to_yaml(msg.object_width, out);
    out << "\n";
  }

  // member: object_height
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "object_height: ";
    rosidl_generator_traits::value_to_yaml(msg.object_height, out);
    out << "\n";
  }

  // member: object_depth
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "object_depth: ";
    rosidl_generator_traits::value_to_yaml(msg.object_depth, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const CuboidAnnotation_Request & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace cuboid_annotation_ros2

namespace rosidl_generator_traits
{

[[deprecated("use cuboid_annotation_ros2::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  cuboid_annotation_ros2::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cuboid_annotation_ros2::srv::to_yaml() instead")]]
inline std::string to_yaml(const cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg)
{
  return cuboid_annotation_ros2::srv::to_yaml(msg);
}

template<>
inline const char * data_type<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>()
{
  return "cuboid_annotation_ros2::srv::CuboidAnnotation_Request";
}

template<>
inline const char * name<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>()
{
  return "cuboid_annotation_ros2/srv/CuboidAnnotation_Request";
}

template<>
struct has_fixed_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace cuboid_annotation_ros2
{

namespace srv
{

inline void to_flow_style_yaml(
  const CuboidAnnotation_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: object_points
  {
    if (msg.object_points.size() == 0) {
      out << "object_points: []";
    } else {
      out << "object_points: [";
      size_t pending_items = msg.object_points.size();
      for (auto item : msg.object_points) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: rvec
  {
    if (msg.rvec.size() == 0) {
      out << "rvec: []";
    } else {
      out << "rvec: [";
      size_t pending_items = msg.rvec.size();
      for (auto item : msg.rvec) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: tvec
  {
    if (msg.tvec.size() == 0) {
      out << "tvec: []";
    } else {
      out << "tvec: [";
      size_t pending_items = msg.tvec.size();
      for (auto item : msg.tvec) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: success
  {
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << ", ";
  }

  // member: message
  {
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const CuboidAnnotation_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: object_points
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.object_points.size() == 0) {
      out << "object_points: []\n";
    } else {
      out << "object_points:\n";
      for (auto item : msg.object_points) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: rvec
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.rvec.size() == 0) {
      out << "rvec: []\n";
    } else {
      out << "rvec:\n";
      for (auto item : msg.rvec) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: tvec
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.tvec.size() == 0) {
      out << "tvec: []\n";
    } else {
      out << "tvec:\n";
      for (auto item : msg.tvec) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: success
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "success: ";
    rosidl_generator_traits::value_to_yaml(msg.success, out);
    out << "\n";
  }

  // member: message
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "message: ";
    rosidl_generator_traits::value_to_yaml(msg.message, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const CuboidAnnotation_Response & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace srv

}  // namespace cuboid_annotation_ros2

namespace rosidl_generator_traits
{

[[deprecated("use cuboid_annotation_ros2::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const cuboid_annotation_ros2::srv::CuboidAnnotation_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  cuboid_annotation_ros2::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use cuboid_annotation_ros2::srv::to_yaml() instead")]]
inline std::string to_yaml(const cuboid_annotation_ros2::srv::CuboidAnnotation_Response & msg)
{
  return cuboid_annotation_ros2::srv::to_yaml(msg);
}

template<>
inline const char * data_type<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>()
{
  return "cuboid_annotation_ros2::srv::CuboidAnnotation_Response";
}

template<>
inline const char * name<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>()
{
  return "cuboid_annotation_ros2/srv/CuboidAnnotation_Response";
}

template<>
struct has_fixed_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<cuboid_annotation_ros2::srv::CuboidAnnotation>()
{
  return "cuboid_annotation_ros2::srv::CuboidAnnotation";
}

template<>
inline const char * name<cuboid_annotation_ros2::srv::CuboidAnnotation>()
{
  return "cuboid_annotation_ros2/srv/CuboidAnnotation";
}

template<>
struct has_fixed_size<cuboid_annotation_ros2::srv::CuboidAnnotation>
  : std::integral_constant<
    bool,
    has_fixed_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>::value &&
    has_fixed_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>::value
  >
{
};

template<>
struct has_bounded_size<cuboid_annotation_ros2::srv::CuboidAnnotation>
  : std::integral_constant<
    bool,
    has_bounded_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>::value &&
    has_bounded_size<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>::value
  >
{
};

template<>
struct is_service<cuboid_annotation_ros2::srv::CuboidAnnotation>
  : std::true_type
{
};

template<>
struct is_service_request<cuboid_annotation_ros2::srv::CuboidAnnotation_Request>
  : std::true_type
{
};

template<>
struct is_service_response<cuboid_annotation_ros2::srv::CuboidAnnotation_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__TRAITS_HPP_
