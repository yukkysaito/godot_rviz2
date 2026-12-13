# Android native viewer (experimental)

Use **godot-project** for all platforms. The editor loads the Linux GDExtension.
The NDK build registers the same 17 viewer classes through
`register_viewer_types.inc`. Both use the same scenes, GDScript, coordinate conversion
and geographic projection. ROS 2 Humble, rclcpp and Cyclone DDS run in the APK.
No proxy or ECU software is required.

**Use a trusted, isolated test network.** DDS Security is disabled. Anyone on
a reachable DDS segment can publish to `/map/vector_map`, including an invalid
LaneletMapBin. Boost binary archive deserialization is unsafe for untrusted
input. Size checks and exception handling do not prevent memory exhaustion
or all possible failures. A ROS domain ID does not authenticate publishers.
Build with `WITH_LANELET=OFF` to exclude that decoder. The START button can send a real autonomous mode request on both
physical devices and emulators. Use an isolated simulation domain for tests.

## Build a debug APK

Run commands at the repository root on an x86-64 Ubuntu host. Install Docker,
a JDK (17 recommended), git, curl, unzip, CMake, binutils, Python 3 and vcstool.
First build the [desktop extension](../README.md) and source the same ROS and
Autoware environment before importing or exporting the project. Set
`AUTOWARE_ROOT` to a checkout containing `src/core/autoware_msgs` and
`src/core/autoware_adapi_msgs` if it is
not in `~/workspace/autoware`. The build reads message definitions and licenses.
Lanelet2 builds also copy the traffic light primitive from
`src/core/autoware_lanelet2_extension` into the build directory. The SDK, AVD, NDK, ROS workspaces, compiler outputs,
templates and editor settings are isolated in the ignored `.android/` directory.

```bash
scripts/setup_android.sh
scripts/build_android.sh --arch x86_64
scripts/build_android.sh --arch arm64-v8a
scripts/export_android.sh
```

Review the SDK licenses requested by sdkmanager. Docker compiles the native
code against API 28 with the NDK and shared libc++. The ROS sources, Lanelet2,
Boost, GeographicLib, tf2 and console_bridge are pinned. The application targets Android 9 or newer
and requires OpenGL ES 3. The output is `.android/dist/viewer.apk`. Verify
that both architectures were built before distributing a dual-ABI APK.
Only debug signing has been tested. After signing, the export script compares
the packaged native libraries and DDS profile byte for byte with the build
outputs and prepared project. To require both ABIs before changing profiles,
run `python3 android/verify_apk.py --require-both .android/dist/viewer.apk`.

* For the GUI run `scripts/export_android.sh --prepare`, then
  `scripts/android_editor.sh`. Select **Project → Export → Android** and
  export with debug enabled. Repeat preparation when the native binaries
  or DDS configuration change. UI edits require only another export.
* `WITH_PERCEPTION=OFF` excludes predicted objects and traffic signals. TF
  is always built in the ROS configuration. Set options for each ABI.
* `WITH_LANELET=OFF` excludes vector maps and geographic projection.
* The export script collects ELF dependencies into the ignored addon directory.
  Both the exporter and desktop CMake use the same descriptor generator.
  The Android fragment is optional. A desktop-only build needs no Android SDK.

## Optional Vulkan export

For closer comparison with desktop Forward+, use an API 36 emulator with a
Vulkan-capable host GPU. Run the emulator in a separate terminal.

```bash
source scripts/android_env.sh
sdkmanager "system-images;android-36;google_apis;x86_64"
API=36 SYSTEM_IMAGE_TAG=google_apis AVD_MEMORY=4096 AVD_CORES=4 scripts/run_android_emulator.sh -feature Vulkan
```

```bash
ANDROID_RENDERER=forward_plus scripts/export_android.sh
APK="$PWD/.android/dist/viewer-forward_plus.apk" scripts/install_android.sh
```

The script uses a temporary project copy and disables Swappy frame pacing
to avoid Vulkan presentation errors in the emulator. Use `mobile` in place
of `forward_plus` in both commands for Forward Mobile. The normal export
uses Compatibility. Initial Vulkan shader compilation can take time.

## Emulator and reproducible input

Enable KVM and check that your user can access `/dev/kvm`. Run
`scripts/run_android_emulator.sh` in another terminal. This starts an
x86-64 AVD using host GPU acceleration. Select an alternative emulator with
`PORT` on startup and the matching `ANDROID_SERIAL` for adb commands.
The scripts default to the standard first emulator port.

```bash
scripts/install_android.sh
POINTCLOUD_MAP=true scripts/emulator_dds.sh
scripts/publish_android_test.sh --map
```

The fixture uses the service client only with a mock at
`/viewer_test/acknowledge`. Do not connect this test configuration to a
vehicle. Reset the saved flags with `scripts/emulator_dds.sh` afterwards.

Use a **separate test domain**. Stop other publishers on the fixture domain.
The test publisher and emulator use domain 57, static loopback peers and
emulator UDP redirects. Reapply the redirects after each emulator restart.
The guest uses the Android Emulator host alias. These addresses are specific
to the emulator, not a physical network. Do not run the fixture alongside the
planning simulator. For simulation, source your simulator workspace and run
`scripts/android_simulator.sh` with the arguments for
`planning_simulator.launch.xml` instead of the last two commands.
Set the initial pose and goal in RViz.

The map fixture needs a Jazzy host with geographic_msgs, sensor_msgs_py,
rmw_cyclonedds_cpp, TF, Lanelet2, Eigen, Boost.Serialization and the public
Autoware intersection test map. Run `scripts/build_android_test_msgs.sh`
after message changes. The fixture publishes a synthetic vehicle, trajectory,
objects, obstacle and static clouds, a route, drivable bounds, signal and
vehicle states, plus projection metadata with a synthetic geographic origin.
It does not establish real-world registration of the sample roads.

With the fixture running, use `scripts/capture_android.sh --map` for the
latest screenshot and process logs. To compare both extensions, source the
desktop workspace and select the fixture's second host participant:

```bash
export ROS_DOMAIN_ID=57 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://$PWD/android/fixture_reader.xml"
scripts/test_android_contract.sh
```

The test installs a temporary probe on the emulator and restores the normal
debug viewer afterwards. It compares each implementation to expected numeric
values for the same messages. Test logs are in `.android/results/`.
`scripts/test_android_host.sh` is a separate host-only Cyclone DDS transport
smoke test. Its generated IDL does not replace the normal rclcpp build.

## Ethernet

Use the Android network settings to assign a unique tablet IPv4 address
on the same subnet as the ROS publishers. Confirm the interface, route and
MTU on the device. The app cannot provision a static address, change kernel
buffer limits or configure jumbo frames. The incoming UDP size depends on
the publisher. Verify that the adapter, switch and tablet can receive it.

```bash
export ANDROID_SERIAL=your-device-serial
scripts/configure_android_dds.sh --inspect
# Set TABLET_IP and ROS_DOMAIN_ID locally. ECU_PEER is optional.
scripts/configure_android_dds.sh "$TABLET_IP" "$ROS_DOMAIN_ID" "${ECU_PEER:-}"
APPLY=1 scripts/configure_android_dds.sh "$TABLET_IP" "$ROS_DOMAIN_ID" "${ECU_PEER:-}"
```

The second invocation saves the profile to the debug app and restarts it.
The override takes precedence over the packaged profile, even after a reinstall
with adb install -r. Never commit a device profile. To bake local settings
into a separate debug build, export the variables and use
`scripts/export_android.sh --vehicle` or `--prepare-vehicle` for the editor.
Do not distribute that APK publicly. Run the normal preparation afterwards
to reset the generated addon. Multicast discovery is enabled by default for
Ethernet. An additional peer does not bypass routing or firewall restrictions.

### Cyclone DDS settings

The [Autoware DDS guide](https://autowarefoundation.github.io/autoware-documentation/main/installation/additional-settings-for-developers/network-configuration/dds-settings/)
describes Linux kernel tuning and a loopback profile for local development.
Binding to `lo` prevents discovery across Ethernet. The Android
[profile generator](vehicle_dds.py) selects the tablet interface by address.

| Setting | Autoware Linux example | Android Ethernet profile |
| --- | --- | --- |
| Network interface | `lo` | Tablet IPv4 address |
| AllowMulticast | `default` | `default` |
| MaxMessageSize | `65500B` | `1400B` |
| SocketReceiveBufferSize | `min="10MB"` | `max="10MB"` |
| WhcHigh | `500kB` | `500kB` |

Android avoids requiring a 10 MB minimum receive buffer. The OS can grant
less. The smaller outgoing message size does not limit incoming datagrams
from other participants. The Linux settings for `net.core.rmem_max`,
`net.ipv4.ipfrag_time` and `net.ipv4.ipfrag_high_thresh` are host settings.
The app does not change them.

Preview the complete profile without a device using documentation-only
addresses and an example domain. The third argument adds a discovery peer.

```bash
python3 android/vehicle_dds.py 192.0.2.1 3 192.0.2.2
```

For deployment, use the tablet's assigned address and the same domain ID as
the publishers. Omit the peer for multicast-only discovery. Keep deployment
values local. No ECU configuration changes are required by the viewer.

## Current scope

The Android ROS build compiles the desktop VectorMap, MapProjection, EgoPose,
Trajectory, VelocityReport, Route, NavigationState,
OperationModeState, SteeringReport, VehicleStatus, BehaviorPath, PointCloud,
DynamicObjects and TrafficLights implementations. Latched route and API states
use reliable transient-local QoS. Lanelet2 centerlines follow preferred IDs in
route order. The shared mini map combines these with the goal and OSM tiles.
[OSM tiles](https://operations.osmfoundation.org/policies/tiles/) require
internet access and may disclose the viewed region to the tile service.

Linux subscribes to the entire static map on `/map/pointcloud_map`.
For that behavior on Android set `POINTCLOUD_MAP=true` and `PARTIAL_MAP=false`
when preparing the active profile. Both paths use the shared PointCloud reader.

The normal export and Ethernet profiles receive obstacle points by default.
Set `CLOUD_TOPIC` to change that topic. For static point clouds, choose one
mode when exporting or generating the device override.

* `POINTCLOUD_MAP=true` subscribes to the full latched PointCloud2. Use this
  only for maps small enough for the device and network. The worker tiles the
  map after the entire message is received.
* `PARTIAL_MAP=true` queries the existing Autoware
  `/map/get_partial_pointcloud_map` service within `PARTIAL_MAP_RADIUS`
  metres (10–500, default 120), refreshing after moving a third of the
  radius. This requires a vector map and a TF path from map to base_link.
  It is enabled by the simulator launcher. Missing service or unsuitable
  responses leave other layers running. The 64 MiB merge limit applies
  after deserialization, so large responses can still exhaust memory.
* Both are off by default outside the simulator. A saved device profile
  overrides packaged settings.

The shared START button requests `/api/operation_mode/change_to_autonomous`
using the same AD API service client as Linux. A button press sends a request
only when the server is available and no request is pending. The service
determines whether the request succeeds. The old `simulation_controls` key
is ignored, including in saved profiles. A device with that key set to false
can now send requests. The contract test targets only the mock service.

The Android extension feeds /tf and /tf_static into tf2::BufferCore.
Cloud transforms use message timestamps. The map origin uses the viewer
frame if available at initialization, otherwise the map centroid.
Three read-only Lanelet2 queries are implemented locally to avoid linking
the full Autoware routing and PCL dependencies. The geometry builder and
traffic light primitive are shared. See [test results](RESULTS.md).
