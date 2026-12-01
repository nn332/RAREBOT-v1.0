#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "moveit_kinematics_plugin::moveit_kinematics_plugin" for configuration ""
set_property(TARGET moveit_kinematics_plugin::moveit_kinematics_plugin APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(moveit_kinematics_plugin::moveit_kinematics_plugin PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libmoveit_kinematics_plugin.so"
  IMPORTED_SONAME_NOCONFIG "libmoveit_kinematics_plugin.so"
  )

list(APPEND _cmake_import_check_targets moveit_kinematics_plugin::moveit_kinematics_plugin )
list(APPEND _cmake_import_check_files_for_moveit_kinematics_plugin::moveit_kinematics_plugin "${_IMPORT_PREFIX}/lib/libmoveit_kinematics_plugin.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
