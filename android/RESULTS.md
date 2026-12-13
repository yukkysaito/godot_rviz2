# Validation

The desktop target was built from a clean colcon build directory on Ubuntu
24.04 with ROS 2 Jazzy and run with Godot 4.7.2 (Vulkan Forward+). The Android
target used the Humble cross-build, NDK r28c, a debug APK and an x86-64 API 28
emulator with host graphics (Compatibility). The desktop extension also built
without an Android manifest.

## Shared fixture

Both targets subscribed to one publisher running `android/publish.py --map`
with a public Autoware intersection fixture. The contract scene exercises the
existing RosBridge autoload and checks that the Parameter reader reports an
undeclared key as absent. The two builds use one registration list for 17
classes. This test covers selected methods. [Filtered logcat](results/lanelet/logcat.txt)
contains messages from the test APK. Timestamps, IDs, device details and
unrelated output are omitted.

| Measurement | Linux and Android |
| --- | --- |
| Ego position in the view (m) | (-218.1618, -0.111217, 244.3673) |
| Ego yaw (rad) | 1.570796 |
| Object position relative to ego (m) | (3, 0.8, -12) |
| Object rotation (rad) | (0, 1.570796, 0) |
| Object size in Godot axes (m) | (4, 1.6, -1.8) |
| First right trajectory vertex relative to ego (m) | (0.899994, 0, 0) |
| Cloud count and first point relative to ego (m) | 320, (1.5, 0.25, 0) |
| Route centerline vertices and goal offset (m) | 3, (0, 0, -50) |
| Static point cloud | Nonempty tile |
| Steering and turn indicator | 0.125 rad, left |
| Signal and drivable bounds | Green, 4 vertices on each side |
| Projection round-trip error (m) | 0.657 |

The projection test uses a synthetic LocalCartesianUTM origin. It checks the
coordinate conversion through Godot's single-precision Vector2, not survey
accuracy. The numeric tests sample vertices rather than checking every point.
Separate visual checks confirmed the car, road alignment, object, trajectory,
cloud and OSM orientation. The fixture uses static and dynamic TF links
between map, odometry, base_link and the cloud sensor. No private map or screenshot is needed to run the tests.

## Other checks

- After a valid map, a non-map frame and an empty payload were rejected.
  The previous map stayed visible. This does not prove archive safety.
- The emulator displayed the map and trajectory with perception disabled.
  A build without perception and Lanelet2 also linked.
- The host DDS smoke test received chatter and trajectory data.
- Both viewers showed the same remaining distance with a planning simulator.
  The emulator displayed the route on the corner and expanded OSM map, the
  goal, the START button, the trajectory, road borders and a partial point
  cloud received directly from the map service. The partial map has less
  distant scenery. Additive point brightness differs between renderers.
- Both clients received a successful mock response on a separate domain
  without a simulation_controls setting.
  No actual mode change, vehicle command or moving-vehicle test was performed.
- The perception-disabled runtime test predates the reader
  refactor. The reduced build was relinked. The current comparison uses full ROS.
- API 36 with host Vulkan displayed the shared scene using Forward Mobile
  and Forward+ after disabling Swappy. Forward+ received a vector map
  and a partial point cloud. The expanded OSM view
  showed the route and goal. No Godot errors appeared in the final
  Forward+ process log during startup and map expansion. The emulator has a different viewport and
  receives only a local point cloud, so images are not pixel-identical.
- The Compatibility emulator reported unsupported screen-space AA and 2D MSAA warnings.
  The desktop logged missing light bulbs in fixture data.
- ARM64 compiled and packaged only. Physical devices, Jetson regression,
  vehicle Ethernet, adverse network conditions, release signing and long
  runs remain unverified.
