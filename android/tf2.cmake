# Build the Humble transform cache without pulling in tf2_ros actions or Python.
set(tf2_dir "${CMAKE_CURRENT_SOURCE_DIR}/../.android/geometry2/tf2")
set(BUILD_SHARED_LIBS OFF)
set(BUILD_TESTING OFF)
add_subdirectory(../.android/console_bridge console_bridge EXCLUDE_FROM_ALL)
target_include_directories(console_bridge PUBLIC "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/console_bridge>")
target_sources(viewer PRIVATE
  ${tf2_dir}/src/buffer_core.cpp ${tf2_dir}/src/cache.cpp
  ${tf2_dir}/src/static_cache.cpp ${tf2_dir}/src/time.cpp)
target_include_directories(viewer SYSTEM PRIVATE "${tf2_dir}/include")
target_link_libraries(viewer PRIVATE console_bridge tf2_msgs__rosidl_typesupport_cpp)
