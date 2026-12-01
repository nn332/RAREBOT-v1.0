// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from robot_kinematics:msg/FKSolution.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__STRUCT_HPP_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'pose'
#include "geometry_msgs/msg/detail/pose__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__robot_kinematics__msg__FKSolution __attribute__((deprecated))
#else
# define DEPRECATED__robot_kinematics__msg__FKSolution __declspec(deprecated)
#endif

namespace robot_kinematics
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct FKSolution_
{
  using Type = FKSolution_<ContainerAllocator>;

  explicit FKSolution_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : pose(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<double, 6>::iterator, double>(this->joint_angles.begin(), this->joint_angles.end(), 0.0);
    }
  }

  explicit FKSolution_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : joint_angles(_alloc),
    pose(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      std::fill<typename std::array<double, 6>::iterator, double>(this->joint_angles.begin(), this->joint_angles.end(), 0.0);
    }
  }

  // field types and members
  using _joint_angles_type =
    std::array<double, 6>;
  _joint_angles_type joint_angles;
  using _pose_type =
    geometry_msgs::msg::Pose_<ContainerAllocator>;
  _pose_type pose;

  // setters for named parameter idiom
  Type & set__joint_angles(
    const std::array<double, 6> & _arg)
  {
    this->joint_angles = _arg;
    return *this;
  }
  Type & set__pose(
    const geometry_msgs::msg::Pose_<ContainerAllocator> & _arg)
  {
    this->pose = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    robot_kinematics::msg::FKSolution_<ContainerAllocator> *;
  using ConstRawPtr =
    const robot_kinematics::msg::FKSolution_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      robot_kinematics::msg::FKSolution_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      robot_kinematics::msg::FKSolution_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__robot_kinematics__msg__FKSolution
    std::shared_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__robot_kinematics__msg__FKSolution
    std::shared_ptr<robot_kinematics::msg::FKSolution_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const FKSolution_ & other) const
  {
    if (this->joint_angles != other.joint_angles) {
      return false;
    }
    if (this->pose != other.pose) {
      return false;
    }
    return true;
  }
  bool operator!=(const FKSolution_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct FKSolution_

// alias to use template instance with default allocator
using FKSolution =
  robot_kinematics::msg::FKSolution_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace robot_kinematics

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION__STRUCT_HPP_
