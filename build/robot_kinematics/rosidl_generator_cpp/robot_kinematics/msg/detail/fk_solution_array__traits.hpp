// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__TRAITS_HPP_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "robot_kinematics/msg/detail/fk_solution_array__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'solutions'
#include "robot_kinematics/msg/detail/fk_solution__traits.hpp"

namespace robot_kinematics
{

namespace msg
{

inline void to_flow_style_yaml(
  const FKSolutionArray & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: solutions
  {
    if (msg.solutions.size() == 0) {
      out << "solutions: []";
    } else {
      out << "solutions: [";
      size_t pending_items = msg.solutions.size();
      for (auto item : msg.solutions) {
        to_flow_style_yaml(item, out);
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
  const FKSolutionArray & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: solutions
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    if (msg.solutions.size() == 0) {
      out << "solutions: []\n";
    } else {
      out << "solutions:\n";
      for (auto item : msg.solutions) {
        if (indentation > 0) {
          out << std::string(indentation, ' ');
        }
        out << "-\n";
        to_block_style_yaml(item, out, indentation + 2);
      }
    }
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const FKSolutionArray & msg, bool use_flow_style = false)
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
  const robot_kinematics::msg::FKSolutionArray & msg,
  std::ostream & out, size_t indentation = 0)
{
  robot_kinematics::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use robot_kinematics::msg::to_yaml() instead")]]
inline std::string to_yaml(const robot_kinematics::msg::FKSolutionArray & msg)
{
  return robot_kinematics::msg::to_yaml(msg);
}

template<>
inline const char * data_type<robot_kinematics::msg::FKSolutionArray>()
{
  return "robot_kinematics::msg::FKSolutionArray";
}

template<>
inline const char * name<robot_kinematics::msg::FKSolutionArray>()
{
  return "robot_kinematics/msg/FKSolutionArray";
}

template<>
struct has_fixed_size<robot_kinematics::msg::FKSolutionArray>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<robot_kinematics::msg::FKSolutionArray>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<robot_kinematics::msg::FKSolutionArray>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__TRAITS_HPP_
