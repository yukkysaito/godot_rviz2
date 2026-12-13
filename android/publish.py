"""Local test fixture. Run only on an isolated test domain."""
import math
import os
import sys
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
from autoware_perception_msgs.msg import (
    ObjectClassification, PredictedObject, PredictedObjects, TrafficLightGroupArray, TrafficLightElement, TrafficLightGroup
)
import rclpy
from autoware_planning_msgs.msg import Trajectory, TrajectoryPoint
from autoware_vehicle_msgs.msg import VelocityReport
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("rviz_android_fixture")
adapter = "--adapter" in sys.argv
if adapter:
    from autoware_internal_planning_msgs.msg import ScoredCandidateTrajectories, ScoredCandidateTrajectory
    path = node.create_publisher(ScoredCandidateTrajectories, "/trajectory_adapter_node/input/trajectories", 1)
else:
    path = node.create_publisher(Trajectory, "/planning/trajectory", 1)
cloud = node.create_publisher(PointCloud2, "/perception/obstacle_segmentation/pointcloud", 1)
points = create_cloud_xyz32(Header(frame_id="base_link"),
    [(i/4, 5*math.cos(i/36)-5+side, 0.25) for i in range(160) for side in (-2,2)])
speed = node.create_publisher(VelocityReport, "/vehicle/status/velocity_status", 1)
chatter = node.create_publisher(String, "/chatter", 1)
msg = Trajectory()
msg.header.frame_id = 'map'
for i in range(51):
    p = TrajectoryPoint()
    p.pose.position.x = 100000.0 + i
    p.pose.position.y = 200000.0 + 5 * (math.cos(i/9) - 1)
    angle = math.atan(-5 * math.sin(i/9) / 9)
    p.pose.orientation.z = math.sin(angle/2)
    p.pose.orientation.w = math.cos(angle/2)
    p.longitudinal_velocity_mps = float(min(12, 5+i, 50-i))
    msg.points.append(p)

tf_pub = node.create_publisher(TFMessage, "/tf", 1)
obj_pub = node.create_publisher(PredictedObjects, "/perception/object_recognition/objects", 1)
lights_pub = node.create_publisher(TrafficLightGroupArray, "/perception/traffic_light_recognition/traffic_signals", 1)
tf = TransformStamped(child_frame_id="base_link")
tf.transform.translation.x = 100000.0
tf.transform.translation.y = 200000.0
tf.transform.rotation.w = 1.0
obj = PredictedObject()
obj.classification = [ObjectClassification(label=ObjectClassification.CAR, probability=1.0)]
pose = obj.kinematics.initial_pose_with_covariance.pose
pose.position.x, pose.position.y, pose.position.z = 100012.0, 200003.0, 0.8
pose.orientation.w = 1.0
obj.shape.dimensions.x, obj.shape.dimensions.y, obj.shape.dimensions.z = 4.0, 1.8, 1.6
light = TrafficLightElement(color=TrafficLightElement.GREEN, status=TrafficLightElement.SOLID_ON)
group = TrafficLightGroup(traffic_light_group_id=42, elements=[light])

if "--map" in sys.argv:
    from autoware_map_msgs.msg import LaneletMapBin, MapProjectorInfo
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from pathlib import Path
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    projection = node.create_publisher(MapProjectorInfo, "/map/map_projector_info", qos)
    # A synthetic georeference for the local test coordinates.
    info = MapProjectorInfo(projector_type=MapProjectorInfo.LOCAL_CARTESIAN_UTM)
    info.map_origin.latitude, info.map_origin.longitude = 35.22, 138.80
    projection.publish(info)
    maps = node.create_publisher(LaneletMapBin, "/map/vector_map", qos)
    lanelet = LaneletMapBin(header=Header(frame_id="map"), name_map="intersection")
    lanelet.data = list(Path(".android/intersection.bin").read_bytes())
    lanelet.header.stamp = node.get_clock().now().to_msg()
    maps.publish(lanelet)
    from autoware_planning_msgs.msg import LaneletRoute, LaneletSegment, LaneletPrimitive, Path as PlanningPath
    from geometry_msgs.msg import Point
    boundaries = node.create_publisher(
        PlanningPath, "/planning/scenario_planning/lane_driving/behavior_planning/path", 1)
    area = PlanningPath(header=lanelet.header)
    area.left_bound = [Point(x=361.1, y=y, z=100.) for y in (599., 609.)]
    area.right_bound = [Point(x=365.1, y=y, z=100.) for y in (599., 609.)]
    from autoware_adapi_v1_msgs.msg import RouteState, OperationModeState
    from autoware_adapi_v1_msgs.srv import ChangeOperationMode

    def acknowledge_probe(_request, response):
        response.status.success = True
        return response

    node.create_service(ChangeOperationMode, "/viewer_test/acknowledge", acknowledge_probe)
    from autoware_vehicle_msgs.msg import SteeringReport, TurnIndicatorsReport
    routes = node.create_publisher(LaneletRoute, "/planning/mission_planning/route", qos)
    states = node.create_publisher(RouteState, "/api/routing/state", qos)
    modes = node.create_publisher(OperationModeState, "/api/operation_mode/state", qos)
    steering = node.create_publisher(SteeringReport, "/vehicle/status/steering_status", 1)
    turns = node.create_publisher(TurnIndicatorsReport, "/vehicle/status/turn_indicators_status", 1)
    cloud_map = node.create_publisher(PointCloud2, "/map/pointcloud_map", qos)
    # Lanelet 3000 belongs to the public intersection test map.
    route = LaneletRoute(header=lanelet.header,
        segments=[LaneletSegment(preferred_primitive=LaneletPrimitive(id=3000))])
    route.start_pose.position.x, route.start_pose.position.y = 363.1, 599.0
    route.goal_pose.position.x, route.goal_pose.position.y = 363.1, 649.0
    route.start_pose.position.z = route.goal_pose.position.z = 100.0
    routes.publish(route)
    states.publish(RouteState(state=RouteState.SET))
    modes.publish(OperationModeState(mode=OperationModeState.STOP, is_autonomous_mode_available=True))
    cloud_map.publish(create_cloud_xyz32(lanelet.header, [(363.1, 600., 101.), (364., 601., 102.)]))
    print(f"Published LaneletMapBin once ({len(lanelet.data)} bytes)", flush=True)
    # Approach the intersection from the south in the fixture's local coordinates.
    tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = 363.1, 599.0, 100.0
    tf.transform.rotation.z = tf.transform.rotation.w = math.sqrt(0.5)
    pose.position.x, pose.position.y, pose.position.z = 366.1, 611.0, 100.8
    # Force a real TF chain. A direct map -> base_link shortcut cannot pass.
    static_tf = node.create_publisher(TFMessage, "/tf_static", qos)
    odom = TransformStamped(header=Header(frame_id="map"), child_frame_id="fixture_odom")
    odom.transform.translation.x = 10.
    odom.transform.rotation.w = 1.
    tf.transform.translation.x -= 10.
    sensor = TransformStamped(header=Header(frame_id="base_link"), child_frame_id="fixture_sensor")
    sensor.transform.translation.x = 1.
    sensor.transform.rotation.w = 1.
    static_tf.publish(TFMessage(transforms=[odom, sensor]))
    pose.orientation = tf.transform.rotation
    for i, p in enumerate(msg.points):
        p.pose.position.x, p.pose.position.y, p.pose.position.z = 363.1, 599.0+i, 100.0
        p.pose.orientation = tf.transform.rotation
    points = create_cloud_xyz32(Header(frame_id="fixture_sensor"),
        [(i/4 - 1., side, 0.25) for i in range(160) for side in (-1.5,1.5)])

def send():
    if "--map" in sys.argv:
        boundaries.publish(area)
        steering.publish(SteeringReport(steering_tire_angle=0.125))
        turns.publish(TurnIndicatorsReport(report=TurnIndicatorsReport.ENABLE_LEFT))
    msg.header.stamp = node.get_clock().now().to_msg()
    tf.header = Header(stamp=msg.header.stamp, frame_id="fixture_odom" if "--map" in sys.argv else "map")
    tf_pub.publish(TFMessage(transforms=[tf]))
    obj_pub.publish(PredictedObjects(header=msg.header, objects=[obj]))
    lights_pub.publish(TrafficLightGroupArray(stamp=msg.header.stamp, traffic_light_groups=[group]))
    if adapter:
        entry = ScoredCandidateTrajectory()
        entry.candidate_trajectory.header = msg.header
        entry.candidate_trajectory.points = msg.points
        path.publish(ScoredCandidateTrajectories(scored_candidate_trajectories=[entry]))
    else:
        path.publish(msg)
    points.header.stamp = msg.header.stamp
    cloud.publish(points)
    speed.publish(VelocityReport(header=msg.header, longitudinal_velocity=5.0))
    chatter.publish(String(data='Ubuntu ' + os.environ['ROS_DISTRO'].capitalize()))

node.create_timer(0.25, send)
from rclpy.executors import ExternalShutdownException
try:
    rclpy.spin(node)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
