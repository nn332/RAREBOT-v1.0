// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from cuboid_annotation_ros2:srv/CuboidAnnotation.idl
// generated code does not contain a copyright notice

#ifndef CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__BUILDER_HPP_
#define CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "cuboid_annotation_ros2/srv/detail/cuboid_annotation__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace cuboid_annotation_ros2
{

namespace srv
{

namespace builder
{

class Init_CuboidAnnotation_Request_object_depth
{
public:
  explicit Init_CuboidAnnotation_Request_object_depth(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg)
  : msg_(msg)
  {}
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request object_depth(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request::_object_depth_type arg)
  {
    msg_.object_depth = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request msg_;
};

class Init_CuboidAnnotation_Request_object_height
{
public:
  explicit Init_CuboidAnnotation_Request_object_height(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Request_object_depth object_height(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request::_object_height_type arg)
  {
    msg_.object_height = std::move(arg);
    return Init_CuboidAnnotation_Request_object_depth(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request msg_;
};

class Init_CuboidAnnotation_Request_object_width
{
public:
  explicit Init_CuboidAnnotation_Request_object_width(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Request_object_height object_width(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request::_object_width_type arg)
  {
    msg_.object_width = std::move(arg);
    return Init_CuboidAnnotation_Request_object_height(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request msg_;
};

class Init_CuboidAnnotation_Request_dist_coeffs
{
public:
  explicit Init_CuboidAnnotation_Request_dist_coeffs(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Request_object_width dist_coeffs(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request::_dist_coeffs_type arg)
  {
    msg_.dist_coeffs = std::move(arg);
    return Init_CuboidAnnotation_Request_object_width(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request msg_;
};

class Init_CuboidAnnotation_Request_camera_matrix
{
public:
  explicit Init_CuboidAnnotation_Request_camera_matrix(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Request_dist_coeffs camera_matrix(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request::_camera_matrix_type arg)
  {
    msg_.camera_matrix = std::move(arg);
    return Init_CuboidAnnotation_Request_dist_coeffs(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request msg_;
};

class Init_CuboidAnnotation_Request_image_path
{
public:
  Init_CuboidAnnotation_Request_image_path()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_CuboidAnnotation_Request_camera_matrix image_path(::cuboid_annotation_ros2::srv::CuboidAnnotation_Request::_image_path_type arg)
  {
    msg_.image_path = std::move(arg);
    return Init_CuboidAnnotation_Request_camera_matrix(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Request msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::cuboid_annotation_ros2::srv::CuboidAnnotation_Request>()
{
  return cuboid_annotation_ros2::srv::builder::Init_CuboidAnnotation_Request_image_path();
}

}  // namespace cuboid_annotation_ros2


namespace cuboid_annotation_ros2
{

namespace srv
{

namespace builder
{

class Init_CuboidAnnotation_Response_message
{
public:
  explicit Init_CuboidAnnotation_Response_message(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response & msg)
  : msg_(msg)
  {}
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response message(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response::_message_type arg)
  {
    msg_.message = std::move(arg);
    return std::move(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response msg_;
};

class Init_CuboidAnnotation_Response_success
{
public:
  explicit Init_CuboidAnnotation_Response_success(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Response_message success(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response::_success_type arg)
  {
    msg_.success = std::move(arg);
    return Init_CuboidAnnotation_Response_message(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response msg_;
};

class Init_CuboidAnnotation_Response_tvec
{
public:
  explicit Init_CuboidAnnotation_Response_tvec(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Response_success tvec(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response::_tvec_type arg)
  {
    msg_.tvec = std::move(arg);
    return Init_CuboidAnnotation_Response_success(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response msg_;
};

class Init_CuboidAnnotation_Response_rvec
{
public:
  explicit Init_CuboidAnnotation_Response_rvec(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response & msg)
  : msg_(msg)
  {}
  Init_CuboidAnnotation_Response_tvec rvec(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response::_rvec_type arg)
  {
    msg_.rvec = std::move(arg);
    return Init_CuboidAnnotation_Response_tvec(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response msg_;
};

class Init_CuboidAnnotation_Response_object_points
{
public:
  Init_CuboidAnnotation_Response_object_points()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_CuboidAnnotation_Response_rvec object_points(::cuboid_annotation_ros2::srv::CuboidAnnotation_Response::_object_points_type arg)
  {
    msg_.object_points = std::move(arg);
    return Init_CuboidAnnotation_Response_rvec(msg_);
  }

private:
  ::cuboid_annotation_ros2::srv::CuboidAnnotation_Response msg_;
};

}  // namespace builder

}  // namespace srv

template<typename MessageType>
auto build();

template<>
inline
auto build<::cuboid_annotation_ros2::srv::CuboidAnnotation_Response>()
{
  return cuboid_annotation_ros2::srv::builder::Init_CuboidAnnotation_Response_object_points();
}

}  // namespace cuboid_annotation_ros2

#endif  // CUBOID_ANNOTATION_ROS2__SRV__DETAIL__CUBOID_ANNOTATION__BUILDER_HPP_
