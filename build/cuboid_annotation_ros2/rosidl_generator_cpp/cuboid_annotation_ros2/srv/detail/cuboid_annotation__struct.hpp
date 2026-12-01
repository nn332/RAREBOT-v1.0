// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#ifndef CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__STRUCT_HPP_
#define CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


#ifndef _WIN32
# define DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Request __attribute__((deprecated))
#else
# define DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Request __declspec(deprecated)
#endif

namespace cuboid_annotation_ros2
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct CuboidAnnotation_Request_
{
  using Type = CuboidAnnotation_Request_<ContainerAllocator>;

  explicit CuboidAnnotation_Request_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->image_path = "";
      this->object_width = 0.0;
      this->object_height = 0.0;
      this->object_depth = 0.0;
    }
  }

  explicit CuboidAnnotation_Request_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : image_path(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->image_path = "";
      this->object_width = 0.0;
      this->object_height = 0.0;
      this->object_depth = 0.0;
    }
  }

  // field types and members
  using _image_path_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _image_path_type image_path;
  using _camera_matrix_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _camera_matrix_type camera_matrix;
  using _dist_coeffs_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _dist_coeffs_type dist_coeffs;
  using _object_width_type =
    double;
  _object_width_type object_width;
  using _object_height_type =
    double;
  _object_height_type object_height;
  using _object_depth_type =
    double;
  _object_depth_type object_depth;

  // setters for named parameter idiom
  Type & set__image_path(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->image_path = _arg;
    return *this;
  }
  Type & set__camera_matrix(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->camera_matrix = _arg;
    return *this;
  }
  Type & set__dist_coeffs(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->dist_coeffs = _arg;
    return *this;
  }
  Type & set__object_width(
    const double & _arg)
  {
    this->object_width = _arg;
    return *this;
  }
  Type & set__object_height(
    const double & _arg)
  {
    this->object_height = _arg;
    return *this;
  }
  Type & set__object_depth(
    const double & _arg)
  {
    this->object_depth = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator> *;
  using ConstRawPtr =
    const cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Request
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Request
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const CuboidAnnotation_Request_ & other) const
  {
    if (this->image_path != other.image_path) {
      return false;
    }
    if (this->camera_matrix != other.camera_matrix) {
      return false;
    }
    if (this->dist_coeffs != other.dist_coeffs) {
      return false;
    }
    if (this->object_width != other.object_width) {
      return false;
    }
    if (this->object_height != other.object_height) {
      return false;
    }
    if (this->object_depth != other.object_depth) {
      return false;
    }
    return true;
  }
  bool operator!=(const CuboidAnnotation_Request_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct CuboidAnnotation_Request_

// alias to use template instance with default allocator
using CuboidAnnotation_Request =
  cuboid_annotation_ros2::srv::CuboidAnnotation_Request_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace cuboid_annotation_ros2


#ifndef _WIN32
# define DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Response __attribute__((deprecated))
#else
# define DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Response __declspec(deprecated)
#endif

namespace cuboid_annotation_ros2
{

namespace srv
{

// message struct
template<class ContainerAllocator>
struct CuboidAnnotation_Response_
{
  using Type = CuboidAnnotation_Response_<ContainerAllocator>;

  explicit CuboidAnnotation_Response_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  explicit CuboidAnnotation_Response_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : message(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->success = false;
      this->message = "";
    }
  }

  // field types and members
  using _object_points_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _object_points_type object_points;
  using _rvec_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _rvec_type rvec;
  using _tvec_type =
    std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>>;
  _tvec_type tvec;
  using _success_type =
    bool;
  _success_type success;
  using _message_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _message_type message;

  // setters for named parameter idiom
  Type & set__object_points(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->object_points = _arg;
    return *this;
  }
  Type & set__rvec(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->rvec = _arg;
    return *this;
  }
  Type & set__tvec(
    const std::vector<double, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<double>> & _arg)
  {
    this->tvec = _arg;
    return *this;
  }
  Type & set__success(
    const bool & _arg)
  {
    this->success = _arg;
    return *this;
  }
  Type & set__message(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->message = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator> *;
  using ConstRawPtr =
    const cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Response
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__cuboid_annotation_ros2__srv__CuboidAnnotation_Response
    std::shared_ptr<cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const CuboidAnnotation_Response_ & other) const
  {
    if (this->object_points != other.object_points) {
      return false;
    }
    if (this->rvec != other.rvec) {
      return false;
    }
    if (this->tvec != other.tvec) {
      return false;
    }
    if (this->success != other.success) {
      return false;
    }
    if (this->message != other.message) {
      return false;
    }
    return true;
  }
  bool operator!=(const CuboidAnnotation_Response_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct CuboidAnnotation_Response_

// alias to use template instance with default allocator
using CuboidAnnotation_Response =
  cuboid_annotation_ros2::srv::CuboidAnnotation_Response_<std::allocator<void>>;

// constant definitions

}  // namespace srv

}  // namespace cuboid_annotation_ros2

namespace cuboid_annotation_ros2
{

namespace srv
{

struct CuboidAnnotation
{
  using Request = cuboid_annotation_ros2::srv::CuboidAnnotation_Request;
  using Response = cuboid_annotation_ros2::srv::CuboidAnnotation_Response;
};

}  // namespace srv

}  // namespace cuboid_annotation_ros2

#endif  // CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__STRUCT_HPP_
