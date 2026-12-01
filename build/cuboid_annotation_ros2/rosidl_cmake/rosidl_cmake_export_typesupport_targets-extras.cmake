# generated from
# rosidl_cmake/cmake/template/rosidl_cmake_export_typesupport_targets.cmake.in

set(_exported_typesupport_targets
  "__rosidl_generator_c:cuboid_annotation_ros2__rosidl_generator_c;__rosidl_typesupport_fastrtps_c:cuboid_annotation_ros2__rosidl_typesupport_fastrtps_c;__rosidl_typesupport_introspection_c:cuboid_annotation_ros2__rosidl_typesupport_introspection_c;__rosidl_typesupport_c:cuboid_annotation_ros2__rosidl_typesupport_c;__rosidl_generator_cpp:cuboid_annotation_ros2__rosidl_generator_cpp;__rosidl_typesupport_fastrtps_cpp:cuboid_annotation_ros2__rosidl_typesupport_fastrtps_cpp;__rosidl_typesupport_introspection_cpp:cuboid_annotation_ros2__rosidl_typesupport_introspection_cpp;__rosidl_typesupport_cpp:cuboid_annotation_ros2__rosidl_typesupport_cpp;__rosidl_generator_py:cuboid_annotation_ros2__rosidl_generator_py")

# populate cuboid_annotation_ros2_TARGETS_<suffix>
if(NOT _exported_typesupport_targets STREQUAL "")
  # loop over typesupport targets
  foreach(_tuple ${_exported_typesupport_targets})
    string(REPLACE ":" ";" _tuple "${_tuple}")
    list(GET _tuple 0 _suffix)
    list(GET _tuple 1 _target)

    set(_target "cuboid_annotation_ros2::${_target}")
    if(NOT TARGET "${_target}")
      # the exported target must exist
      message(WARNING "Package 'cuboid_annotation_ros2' exports the typesupport target '${_target}' which doesn't exist")
    else()
      list(APPEND cuboid_annotation_ros2_TARGETS${_suffix} "${_target}")
    endif()
  endforeach()
endif()
