// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from robot_kinematics:srv/SolveIK.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__BUILDER_HPP_
#define ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "robot_kinematics/srv/detail/solve_ik__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace robot_kinematics
{

namespace srv
{

namespace builder
{

class Init_SolveIK_Request_seed_state
{
public:
  explicit Init_SolveIK_Request_seed_state(::robot_kinematics::srv::SolveIK_Request & msg)
  : msg_(msg)
  {}
  ::robot_kinematics::srv::SolveIK_Request seed_state(::robot_kinematics::srv::SolveIK_Request::_seed_state_type arg)
  {
    msg_.seed_state = std::move(arg);
    return std::move(msg_);
  }

private:
  ::robot_kinematics::srv::SolveIK_Request msg_;
};

class Init_SolveIK_Request_joint_names
{
public:
  explicit Init_SolveIK_Request_joint_names(::robot_kinematics::srv::SolveIK_Request & msg)
  : msg_(msg)
  {}
  Init_SolveIK_Request_seed_state joint_names(::robot_kinematics::srv::SolveIK_Request::_joint_names_type arg)
  {
    msg_.joint_names = std::move(arg);
    return Init_SolveIK_Request_seed_state(msg_);
  }

private:
  ::robot_kinematics::srv::SolveIK_Request msg_;
};

class Init_SolveIK_Request_target_pose
{
public:
  Init_SolveIK_Request_target_pose()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SolveIK_Request_joint_names target_pose(::robot_kinematics::srv::SolveIK_Request::_target_pose_type arg)
  {
    msg_.target_pose = std::move(arg);
    return Init_SolveIK_Request_joint_names(msg_);
  }

private:
  ::robot_kinematics::srv::SolveIK_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::robot_kinematics::srv::SolveIK_Request>()
{
  return robot_kinematics::srv::builder::Init_SolveIK_Request_target_pose();
}

}  // namespace robot_kinematics


namespace robot_kinematics
{

namespace srv
{

namespace builder
{

class Init_SolveIK_Response_error_msg
{
public:
  explicit Init_SolveIK_Response_error_msg(::robot_kinematics::srv::SolveIK_Response & msg)
  : msg_(msg)
  {}
  ::robot_kinematics::srv::SolveIK_Response error_msg(::robot_kinematics::srv::SolveIK_Response::_error_msg_type arg)
  {
    msg_.error_msg = std::move(arg);
    return std::move(msg_);
  }

private:
  ::robot_kinematics::srv::SolveIK_Response msg_;
};

class Init_SolveIK_Response_error_code
{
public:
  explicit Init_SolveIK_Response_error_code(::robot_kinematics::srv::SolveIK_Response & msg)
  : msg_(msg)
  {}
  Init_SolveIK_Response_error_msg error_code(::robot_kinematics::srv::SolveIK_Response::_error_code_type arg)
  {
    msg_.error_code = std::move(arg);
    return Init_SolveIK_Response_error_msg(msg_);
  }

private:
  ::robot_kinematics::srv::SolveIK_Response msg_;
};

class Init_SolveIK_Response_solution
{
public:
  Init_SolveIK_Response_solution()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SolveIK_Response_error_code solution(::robot_kinematics::srv::SolveIK_Response::_solution_type arg)
  {
    msg_.solution = std::move(arg);
    return Init_SolveIK_Response_error_code(msg_);
  }

private:
  ::robot_kinematics::srv::SolveIK_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::robot_kinematics::srv::SolveIK_Response>()
{
  return robot_kinematics::srv::builder::Init_SolveIK_Response_solution();
}

}  // namespace robot_kinematics

#endif  // ROBOT_KINEMATICS__SRV__DETAIL__SOLVE_IK__BUILDER_HPP_
