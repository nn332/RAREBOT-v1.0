// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__BUILDER_HPP_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "robot_kinematics/msg/detail/fk_solution_array__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace robot_kinematics
{

namespace msg
{

namespace builder
{

class Init_FKSolutionArray_solutions
{
public:
  explicit Init_FKSolutionArray_solutions(::robot_kinematics::msg::FKSolutionArray & msg)
  : msg_(msg)
  {}
  ::robot_kinematics::msg::FKSolutionArray solutions(::robot_kinematics::msg::FKSolutionArray::_solutions_type arg)
  {
    msg_.solutions = std::move(arg);
    return std::move(msg_);
  }

private:
  ::robot_kinematics::msg::FKSolutionArray msg_;
};

class Init_FKSolutionArray_header
{
public:
  Init_FKSolutionArray_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_FKSolutionArray_solutions header(::robot_kinematics::msg::FKSolutionArray::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_FKSolutionArray_solutions(msg_);
  }

private:
  ::robot_kinematics::msg::FKSolutionArray msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::robot_kinematics::msg::FKSolutionArray>()
{
  return robot_kinematics::msg::builder::Init_FKSolutionArray_header();
}

}  // namespace robot_kinematics

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__BUILDER_HPP_
