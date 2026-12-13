# Source with a dedicated workspace in $ws and host or android as argument.
packages=(autoware_adapi_v1_msgs autoware_planning_msgs autoware_vehicle_msgs)
if [[ $1 != host ]]; then packages+=(tf2_msgs); fi
if [[ ${WITH_LANELET:-ON} == ON ]]; then
  packages+=(autoware_map_msgs)
  if [[ $1 != host ]]; then
    geo=$PWD/.android/geographic_info
    if [[ ! -d $geo/.git ]]; then
      git clone --depth 1 --branch 1.0.6 https://github.com/ros-geographic-info/geographic_info "$geo"
    fi
    test "$(git -C "$geo" rev-parse HEAD)" = 24806adc767414eb3a34a58aefeb648ee415b09a
    packages+=(geographic_msgs)
  fi
fi
if [[ ${WITH_PERCEPTION:-ON} == ON ]]; then
  packages+=(autoware_perception_msgs)
fi
for package in "${packages[@]}"; do
  dependency=
  license=Apache-2.0
  dst=$ws/src/$package
  mkdir -p "$dst/msg"
  if [[ $package == autoware_planning_msgs ]]; then
    names=(Trajectory TrajectoryPoint LaneletRoute LaneletSegment LaneletPrimitive Path PathPoint)
  elif [[ $package == autoware_adapi_v1_msgs ]]; then
    names=()
    api=${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_adapi_msgs/$package
    mkdir -p "$dst/srv"
    cp "$api/operation_mode/srv/ChangeOperationMode.srv" "$dst/srv/"
    cp "$api/common/msg/ResponseStatus.msg" "$api/routing/msg/RouteState.msg" "$api/operation_mode/msg/OperationModeState.msg" "$dst/msg/"
  elif [[ $package == autoware_map_msgs ]]; then
    names=(LaneletMapBin MapProjectorInfo AreaInfo PointCloudMapCellWithID PointCloudMapCellMetaData)
    dependency="geographic_msgs sensor_msgs"
    mkdir -p "$dst/srv"
    cp "${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_msgs/$package/srv/GetPartialPointCloudMap.srv" "$dst/srv/"
  elif [[ $package == geographic_msgs ]]; then
    license=BSD
    names=()
    cp "$geo/geographic_msgs/msg/GeoPoint.msg" "$dst/msg/"
  elif [[ $package == autoware_perception_msgs ]]; then
    names=(PredictedObjects PredictedObject PredictedObjectKinematics PredictedPath Shape ObjectClassification TrafficLightGroupArray TrafficLightGroup TrafficLightElement PredictedTrafficLightState)
  elif [[ $package == tf2_msgs ]]; then
    names=()
    docker run --rm --network none --entrypoint cat godot-rviz-ndk /opt/ros/humble/share/tf2_msgs/msg/TFMessage.msg > "$dst/msg/TFMessage.msg"
  else
    names=(VelocityReport TurnIndicatorsReport SteeringReport)
  fi
  for name in "${names[@]}"; do
    cp "${AUTOWARE_ROOT:-$HOME/workspace/autoware}/src/core/autoware_msgs/$package/msg/$name.msg" "$dst/msg/"
  done
  cat > "$dst/CMakeLists.txt" <<CMAKE
cmake_minimum_required(VERSION 3.16)
project($package)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(unique_identifier_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
${dependency:+find_package(geographic_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)}
file(GLOB msgs RELATIVE "\${CMAKE_CURRENT_SOURCE_DIR}" msg/*.msg srv/*.srv)
rosidl_generate_interfaces(\${PROJECT_NAME} \${msgs} DEPENDENCIES $dependency unique_identifier_msgs geometry_msgs std_msgs builtin_interfaces)
ament_package()
CMAKE
  cat > "$dst/package.xml" <<XML
<package format="3">
<name>$package</name><version>0.0.1</version><description>Android message subset</description>
<maintainer email="noreply@example.com">Local build</maintainer><license>$license</license>
<buildtool_depend>ament_cmake</buildtool_depend><build_depend>rosidl_default_generators</build_depend>
<depend>unique_identifier_msgs</depend><depend>geometry_msgs</depend><depend>builtin_interfaces</depend><depend>std_msgs</depend>
${dependency:+<depend>geographic_msgs</depend><depend>sensor_msgs</depend>}
<member_of_group>rosidl_interface_packages</member_of_group>
<export><build_type>ament_cmake</build_type></export></package>
XML
done
