// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from robot_kinematics:msg/FKSolutionArray.idl
// generated code does not contain a copyright notice

#ifndef ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__STRUCT_HPP_
#define ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"
// Member 'solutions'
#include "robot_kinematics/msg/detail/fk_solution__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__robot_kinematics__msg__FKSolutionArray __attribute__((deprecated))
#else
# define DEPRECATED__robot_kinematics__msg__FKSolutionArray __declspec(deprecated)
#endif

namespace robot_kinematics
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct FKSolutionArray_
{
  using Type = FKSolutionArray_<ContainerAllocator>;

  explicit FKSolutionArray_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    (void)_init;
  }

  explicit FKSolutionArray_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    (void)_init;
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _solutions_type =
    std::vector<robot_kinematics::msg::FKSolution_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<robot_kinematics::msg::FKSolution_<ContainerAllocator>>>;
  _solutions_type solutions;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__solutions(
    const std::vector<robot_kinematics::msg::FKSolution_<ContainerAllocator>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<robot_kinematics::msg::FKSolution_<ContainerAllocator>>> & _arg)
  {
    this->solutions = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    robot_kinematics::msg::FKSolutionArray_<ContainerAllocator> *;
  using ConstRawPtr =
    const robot_kinematics::msg::FKSolutionArray_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      robot_kinematics::msg::FKSolutionArray_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      robot_kinematics::msg::FKSolutionArray_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__robot_kinematics__msg__FKSolutionArray
    std::shared_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__robot_kinematics__msg__FKSolutionArray
    std::shared_ptr<robot_kinematics::msg::FKSolutionArray_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const FKSolutionArray_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->solutions != other.solutions) {
      return false;
    }
    return true;
  }
  bool operator!=(const FKSolutionArray_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct FKSolutionArray_

// alias to use template instance with default allocator
using FKSolutionArray =
  robot_kinematics::msg::FKSolutionArray_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace robot_kinematics

#endif  // ROBOT_KINEMATICS__MSG__DETAIL__FK_SOLUTION_ARRAY__STRUCT_HPP_
