set(ll "${CMAKE_CURRENT_SOURCE_DIR}/../.android/lanelet")
set(boost "${CMAKE_CURRENT_SOURCE_DIR}/../.android/map-deps/boost_1_83_0")
file(GLOB core "${ll}/lanelet2_core/src/*.cpp")
add_library(map_core OBJECT ${core})
foreach(unit archive_exception basic_archive basic_iarchive basic_iserializer
    basic_pointer_iserializer basic_serializer_map binary_iarchive
    extended_type_info extended_type_info_typeid void_cast)
  target_sources(map_core PRIVATE "${boost}/libs/serialization/src/${unit}.cpp")
endforeach()
target_include_directories(map_core PUBLIC "${ll}/lanelet2_core/include"
  "${ll}/lanelet2_io/include" "${boost}" /usr/include/eigen3)
target_compile_options(map_core PRIVATE -O1 -g0 -Wno-deprecated-declarations)
set(extension "${CMAKE_CURRENT_SOURCE_DIR}/../.android/autoware_lanelet2_extension")
target_sources(viewer PRIVATE ${shared}/vector_map.cpp ${shared}/map_projection.cpp
  "${extension}/autoware_traffic_light.cpp")
target_include_directories(viewer PRIVATE "${extension}/include")
target_include_directories(viewer PRIVATE ../godot_rviz2/thirdparty)
target_link_libraries(viewer PRIVATE map_core autoware_map_msgs__rosidl_typesupport_cpp)
target_compile_definitions(viewer PRIVATE WITH_LANELET)

set(BUILD_SHARED_LIBS OFF)
set(BUILD_MANPAGES OFF CACHE BOOL "")
set(CONVERT_WARNINGS_TO_ERRORS OFF CACHE BOOL "")
add_subdirectory(../.android/geographiclib geographiclib EXCLUDE_FROM_ALL)
target_link_libraries(viewer PRIVATE GeographicLib_STATIC)
target_include_directories(viewer PRIVATE ../godot_rviz2/include)
