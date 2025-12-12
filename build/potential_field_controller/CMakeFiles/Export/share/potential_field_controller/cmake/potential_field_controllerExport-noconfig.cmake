#----------------------------------------------------------------
# Generated CMake target import file.
#----------------------------------------------------------------

# Commands may need to know the format version.
set(CMAKE_IMPORT_FILE_VERSION 1)

# Import target "potential_field_controller::potential_field_controller_plugin" for configuration ""
set_property(TARGET potential_field_controller::potential_field_controller_plugin APPEND PROPERTY IMPORTED_CONFIGURATIONS NOCONFIG)
set_target_properties(potential_field_controller::potential_field_controller_plugin PROPERTIES
  IMPORTED_LOCATION_NOCONFIG "${_IMPORT_PREFIX}/lib/libpotential_field_controller_plugin.so"
  IMPORTED_SONAME_NOCONFIG "libpotential_field_controller_plugin.so"
  )

list(APPEND _IMPORT_CHECK_TARGETS potential_field_controller::potential_field_controller_plugin )
list(APPEND _IMPORT_CHECK_FILES_FOR_potential_field_controller::potential_field_controller_plugin "${_IMPORT_PREFIX}/lib/libpotential_field_controller_plugin.so" )

# Commands beyond this point should not need to know the version.
set(CMAKE_IMPORT_FILE_VERSION)
