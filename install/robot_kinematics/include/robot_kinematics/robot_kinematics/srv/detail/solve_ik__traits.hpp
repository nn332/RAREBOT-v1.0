// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from robot_kinematics:srv/SolveIK.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__TRAITS_HPP_
#define ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "robot_kinematics/srv/detail/solve_ik__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'target_pose'
#include "geometry_msgs/msg/detail/pose__traits.hpp"

namespace robot_kinematics
{

namespace srv
{

inline void to_flow_style_yaml(
  const SolveIK_Request & msg,
  std::ostream & out)
{
  out << "{";
  // member: target_pose
  {
    out << "target_pose: ";
    to_flow_style_yaml(msg.target_pose, out);
    out << ", ";
  }

  // member: joint_names
  {
    if (msg.joint_names.size() == 0) {
      out << "joint_names: []";
    } else {
      out << "joint_names: [";
      size_t pending_items = msg.joint_names.size();
      for (auto item : msg.joint_names) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: seed_state
  {
    if (msg.seed_state.size() == 0) {
      out << "seed_state: []";
    } else {
      out << "seed_state: [";
      size_t pending_items = msg.seed_state.size();
      for (auto item : msg.seed_state) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SolveIK_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: target_pose
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "target_pose:\n";
    to_block_style_yaml(msg.target_pose, out, indentation + 2);
  }

  // member: joint_names
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.joint_names.size() == 0) {
      out << "joint_names: []\n";
    } else {
      out << "joint_names:\n";
      for (auto item : msg.joint_names) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: seed_state
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.seed_state.size() == 0) {
      out << "seed_state: []\n";
    } else {
      out << "seed_state:\n";
      for (auto item : msg.seed_state) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SolveIK_Request & msg, bool use_flow_style = false)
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

}  // namespace robot_kinematics

namespace rosidl_generator_traits
{

[[deprecated("use robot_kinematics::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const robot_kinematics::srv::SolveIK_Request & msg,
  std::ostream & out, size_t indentation = 0)
{
  robot_kinematics::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use robot_kinematics::srv::to_yaml() instead")]]
inline std::string to_yaml(const robot_kinematics::srv::SolveIK_Request & msg)
{
  return robot_kinematics::srv::to_yaml(msg);
}

template<>
inline const char * data_type<robot_kinematics::srv::SolveIK_Request>()
{
  return "robot_kinematics::srv::SolveIK_Request";
}

template<>
inline const char * name<robot_kinematics::srv::SolveIK_Request>()
{
  return "robot_kinematics/srv/SolveIK_Request";
}

template<>
struct has_fixed_size<robot_kinematics::srv::SolveIK_Request>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<robot_kinematics::srv::SolveIK_Request>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<robot_kinematics::srv::SolveIK_Request>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace robot_kinematics
{

namespace srv
{

inline void to_flow_style_yaml(
  const SolveIK_Response & msg,
  std::ostream & out)
{
  out << "{";
  // member: solution
  {
    if (msg.solution.size() == 0) {
      out << "solution: []";
    } else {
      out << "solution: [";
      size_t pending_items = msg.solution.size();
      for (auto item : msg.solution) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: error_code
  {
    out << "error_code: ";
    rosidl_generator_traits::value_to_yaml(msg.error_code, out);
    out << ", ";
  }

  // member: error_msg
  {
    out << "error_msg: ";
    rosidl_generator_traits::value_to_yaml(msg.error_msg, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SolveIK_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: solution
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.solution.size() == 0) {
      out << "solution: []\n";
    } else {
      out << "solution:\n";
      for (auto item : msg.solution) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: error_code
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "error_code: ";
    rosidl_generator_traits::value_to_yaml(msg.error_code, out);
    out << "\n";
  }

  // member: error_msg
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "error_msg: ";
    rosidl_generator_traits::value_to_yaml(msg.error_msg, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SolveIK_Response & msg, bool use_flow_style = false)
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

}  // namespace robot_kinematics

namespace rosidl_generator_traits
{

[[deprecated("use robot_kinematics::srv::to_block_style_yaml() instead")]]
inline void to_yaml(
  const robot_kinematics::srv::SolveIK_Response & msg,
  std::ostream & out, size_t indentation = 0)
{
  robot_kinematics::srv::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use robot_kinematics::srv::to_yaml() instead")]]
inline std::string to_yaml(const robot_kinematics::srv::SolveIK_Response & msg)
{
  return robot_kinematics::srv::to_yaml(msg);
}

template<>
inline const char * data_type<robot_kinematics::srv::SolveIK_Response>()
{
  return "robot_kinematics::srv::SolveIK_Response";
}

template<>
inline const char * name<robot_kinematics::srv::SolveIK_Response>()
{
  return "robot_kinematics/srv/SolveIK_Response";
}

template<>
struct has_fixed_size<robot_kinematics::srv::SolveIK_Response>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<robot_kinematics::srv::SolveIK_Response>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<robot_kinematics::srv::SolveIK_Response>
  : std::true_type {};

}  // namespace rosidl_generator_traits

namespace rosidl_generator_traits
{

template<>
inline const char * data_type<robot_kinematics::srv::SolveIK>()
{
  return "robot_kinematics::srv::SolveIK";
}

template<>
inline const char * name<robot_kinematics::srv::SolveIK>()
{
  return "robot_kinematics/srv/SolveIK";
}

template<>
struct has_fixed_size<robot_kinematics::srv::SolveIK>
  : std::integral_constant<
    bool,
    has_fixed_size<robot_kinematics::srv::SolveIK_Request>::value &&
    has_fixed_size<robot_kinematics::srv::SolveIK_Response>::value
  >
{
};

template<>
struct has_bounded_size<robot_kinematics::srv::SolveIK>
  : std::integral_constant<
    bool,
    has_bounded_size<robot_kinematics::srv::SolveIK_Request>::value &&
    has_bounded_size<robot_kinematics::srv::SolveIK_Response>::value
  >
{
};

template<>
struct is_service<robot_kinematics::srv::SolveIK>
  : std::true_type
{
};

template<>
struct is_service_request<robot_kinematics::srv::SolveIK_Request>
  : std::true_type
{
};

template<>
struct is_service_response<robot_kinematics::srv::SolveIK_Response>
  : std::true_type
{
};

}  // namespace rosidl_generator_traits

#endif  // ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__TRAITS_HPP_
