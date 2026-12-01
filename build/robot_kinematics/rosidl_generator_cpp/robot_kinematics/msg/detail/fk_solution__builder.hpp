// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from robot_kinematics:msg/FKSolution.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__BUILDER_HPP_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "robot_kinematics/msg/detail/fk_solution__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace robot_kinematics
{

namespace msg
{

namespace builder
{

class Init_FKSolution_pose
{
public:
  explicit Init_FKSolution_pose(::robot_kinematics::msg::FKSolution & msg)
  : msg_(msg)
  {}
  ::robot_kinematics::msg::FKSolution pose(::robot_kinematics::msg::FKSolution::_pose_type arg)
  {
    msg_.pose = std::move(arg);
    return std::move(msg_);
  }

private:
  ::robot_kinematics::msg::FKSolution msg_;
};

class Init_FKSolution_joint_angles
{
public:
  Init_FKSolution_joint_angles()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_FKSolution_pose joint_angles(::robot_kinematics::msg::FKSolution::_joint_angles_type arg)
  {
    msg_.joint_angles = std::move(arg);
    return Init_FKSolution_pose(msg_);
  }

private:
  ::robot_kinematics::msg::FKSolution msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::robot_kinematics::msg::FKSolution>()
{
  return robot_kinematics::msg::builder::Init_FKSolution_joint_angles();
}

}  // namespace robot_kinematics

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__BUILDER_HPP_
