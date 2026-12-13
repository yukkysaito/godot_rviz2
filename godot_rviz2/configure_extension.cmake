# Shared by the desktop build and the Android packager.
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/../GODOT_VERSION" version LIMIT_COUNT 1)
string(REGEX MATCH "^[0-9]+[.][0-9]+" GODOT_API_VERSION "${version}")
set(manifest "${GODOT_ADDON_DIR}/android/extension.inc")
if(NOT CMAKE_SCRIPT_MODE_FILE)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${manifest}")
endif()
set(ANDROID_EXTENSION "")
if(EXISTS "${manifest}")
  file(READ "${manifest}" ANDROID_EXTENSION)
endif()
configure_file("${CMAKE_CURRENT_LIST_DIR}/godot_rviz2.gdextension.in"
  "${GODOT_ADDON_DIR}/godot_rviz2.gdextension" @ONLY)
