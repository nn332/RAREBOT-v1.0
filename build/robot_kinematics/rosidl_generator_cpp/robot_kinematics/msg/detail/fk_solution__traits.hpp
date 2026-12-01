// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from robot_kinematics:msg/FKSolution.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__TRAITS_HPP_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "robot_kinematics/msg/detail/fk_solution__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'pose'
#include "geometry_msgs/msg/detail/pose__traits.hpp"

namespace robot_kinematics
{

namespace msg
{

inline void to_flow_style_yaml(
  const FKSolution & msg,
  std::ostream & out)
{
  out << "{";
  // member: joint_angles
  {
    if (msg.joint_angles.size() == 0) {
      out << "joint_angles: []";
    } else {
      out << "joint_angles: [";
      size_t pending_items = msg.joint_angles.size();
      for (auto item : msg.joint_angles) {
        rosidl_generator_traits::value_to_yaml(item, out);
        if (--pending_items > 0) {
          out << ", ";
        }
      }
      out << "]";
    }
    out << ", ";
  }

  // member: pose
  {
    out << "pose: ";
    to_flow_style_yaml(msg.pose, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const FKSolution & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: joint_angles
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.joint_angles.size() == 0) {
      out << "joint_angles: []\n";
    } else {
      out << "joint_angles:\n";
      for (auto item : msg.joint_angles) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "- ";
        rosidl_generator_traits::value_to_yaml(item, out);
        out << "\n";
      }
    }
  }

  // member: pose
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pose:\n";
    to_block_style_yaml(msg.pose, out, indentation + 2);
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const FKSolution & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace robot_kinematics

namespace rosidl_generator_traits
{

[[deprecated("use robot_kinematics::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const robot_kinematics::msg::FKSolution & msg,
  std::ostream & out, size_t indentation = 0)
{
  robot_kinematics::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use robot_kinematics::msg::to_yaml() instead")]]
inline std::string to_yaml(const robot_kinematics::msg::FKSolution & msg)
{
  return robot_kinematics::msg::to_yaml(msg);
}

template<>
inline const char * data_type<robot_kinematics::msg::FKSolution>()
{
  return "robot_kinematics::msg::FKSolution";
}

template<>
inline const char * name<robot_kinematics::msg::FKSolution>()
{
  return "robot_kinematics/msg/FKSolution";
}

template<>
struct has_fixed_size<robot_kinematics::msg::FKSolution>
  : std::integral_constant<bool, has_fixed_size<geometry_msgs::msg::Pose>::value> {};

template<>
struct has_bounded_size<robot_kinematics::msg::FKSolution>
  : std::integral_constant<bool, has_bounded_size<geometry_msgs::msg::Pose>::value> {};

template<>
struct is_message<robot_kinematics::msg::FKSolution>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__TRAITS_HPP_
