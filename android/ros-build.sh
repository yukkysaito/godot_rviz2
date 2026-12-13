#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp RCL_LOGGING_IMPLEMENTATION=rcl_logging_noop
export STATIC_ROSIDL_TYPESUPPORT_C=rosidl_typesupport_introspection_c
export STATIC_ROSIDL_TYPESUPPORT_CPP=rosidl_typesupport_introspection_cpp
export MAKEFLAGS=-j4
cd /work
extras=(tf2_msgs autoware_adapi_v1_msgs)
if [[ ${WITH_LANELET:-ON} == ON ]]; then extras+=(autoware_map_msgs); fi
if [[ ${WITH_PERCEPTION:-ON} == ON ]]; then extras+=(autoware_perception_msgs); fi
colcon build --merge-install --base-paths src --packages-up-to "${extras[@]}" autoware_planning_msgs autoware_vehicle_msgs sensor_msgs rclcpp rmw_cyclonedds_cpp rcl_logging_noop \
 --packages-ignore rcl_logging_android rcl_logging_spdlog test_msgs rosidl_generator_py \
 --packages-ignore-regex 'ament_(?!index_cpp).*' 'mimick_vendor' 'osrf_testing_tools_cpp' 'domain_coordinator' \
 --parallel-workers 4 --cmake-args \
 -DCMAKE_TOOLCHAIN_FILE=/ndk/build/cmake/android.toolchain.cmake \
 -DANDROID_ABI="$1" -DANDROID_PLATFORM=android-28 -DANDROID_STL=c++_shared \
 -DCMAKE_DISABLE_FIND_PACKAGE_rosidl_generator_py=ON \
 -DCMAKE_DISABLE_FIND_PACKAGE_rosidl_typesupport_fastrtps_c=ON -DCMAKE_DISABLE_FIND_PACKAGE_rosidl_typesupport_fastrtps_cpp=ON \
 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_SHARED_LIBS=ON \
 -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 \
 -DCMAKE_FIND_ROOT_PATH_MODE_PACKAGE=BOTH -DCMAKE_FIND_ROOT_PATH=/work/install \
 -DRMW_IMPLEMENTATION=rmw_cyclonedds_cpp -DRMW_IMPLEMENTATION_DISABLE_RUNTIME_SELECTION=ON \
 -DRCL_LOGGING_IMPLEMENTATION=rcl_logging_noop -DTRACETOOLS_DISABLED=ON \
 -DENABLE_SECURITY=OFF -DENABLE_SSL=OFF -DBUILD_IDLC=OFF -DBUILD_DDSPERF=OFF
