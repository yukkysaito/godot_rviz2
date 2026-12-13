extends Node

# Exercise the real autoload against android/publish.py --map.
# This test talks only to the isolated fixture, never to an Autoware control service.
var probe := OperationModeChanger.new()
var cloud_ready := false
var started := Time.get_ticks_msec()

func _ready() -> void:
	var parameters := Parameter.new()
	if parameters.has_parameter("viewer_fixture_undeclared"):
		get_tree().quit(1)
		return
	probe.create_client("/viewer_test/acknowledge")

func _process(_delta: float) -> void:
	if Time.get_ticks_msec() - started > 30000:
		push_error("Timed out waiting for fixture topics")
		get_tree().quit(1)
		return
	if not RosBridge.is_map_ready or not RosBridge.is_ego_pose_ready():
		return
	if not RosBridge.map_projection.is_available() or not RosBridge.trajectory.has_new():
		return
	if not RosBridge.objects.has_new() or not RosBridge.obstacle_segmentation.has_new():
		return
	if not RosBridge.has_active_route() or RosBridge.route_line.size() < 2:
		return
	if not RosBridge.routing_state.has_route() or not RosBridge.operation_mode.is_autonomous_mode_available():
		return
	if not RosBridge.turn_left or not is_equal_approx(RosBridge.steering_angle, 0.125):
		return
	var signals := RosBridge.traffic_signals.get_traffic_light_status()
	if signals.is_empty() or signals[0].status_elements[0].color != "green":
		return
	var area := RosBridge.behavior_path.get_drivable_area_triangle_strip(0.1)
	if area.get("left_line", []).size() != 4 or area.get("right_line", []).size() != 4:
		return
	var cloud := RosBridge.pointcloud_map
	if not cloud_ready and cloud.has_new() and cloud.start_tiles("map", PackedFloat64Array([0.5]), 100.0, RosBridge.get_ego_position()):
		cloud.set_old()
	if not cloud_ready:
		for tile in cloud.take_tiles():
			if cloud.get_tile_points(tile.id, 0).size() > 0:
				cloud_ready = true
		if not cloud_ready:
			return
	if probe.get_request_state() == "idle" and probe.is_server_ready():
		probe.change_to_autonomous_mode()
	if probe.get_request_state() != "succeeded":
		return
	var ego := RosBridge.get_ego_position()
	var strip := RosBridge.trajectory.get_trajectory_triangle_strip(1.8)
	var objects := RosBridge.objects.get_dynamic_object_list(false)
	var points := RosBridge.obstacle_segmentation.get_pointcloud("map")
	if points.is_empty() or objects.is_empty() or strip.is_empty():
		return
	var car: Dictionary = objects[0]
	var ll := RosBridge.map_projection.to_lat_lon(ego)
	var back := RosBridge.map_projection.from_lat_lon(ll.x, ll.y)
	var error := Vector2(back.x - ego.x, back.z - ego.z).length()
	print("Fixture ego=", ego, " yaw=", RosBridge.get_ego_yaw(), " size=", car.size,
		" rotation=", car.rotation, " object=", car.position - ego,
		" right=", strip[0].position - ego, " cloud=", points[0]-ego,
		" count=", points.size(), " roundtrip=", error)
	print("Fixture route vertices=", RosBridge.route_line.size(), " map cloud=", cloud_ready)
	var ok: bool = (RosBridge.goal_position.distance_to(ego + Vector3(0, 0, -50)) < 0.001
		and absf(RosBridge.get_ego_yaw() - PI/2) < 0.001
		and car.rotation.distance_to(Vector3(0, PI/2, 0)) < 0.001
		and car.size.distance_to(Vector3(4, 1.6, -1.8)) < 0.001
		and car.position.distance_to(ego + Vector3(3, 0.8, -12)) < 0.001
		and strip[0].position.distance_to(ego + Vector3(0.9, 0, 0)) < 0.001
		and points.size() == 320
		and points[0].distance_to(ego + Vector3(1.5, 0.25, 0)) < 0.001
		and error < 1.0 and RosBridge.has_map_publisher())
	print("Fixture contract ", "PASS" if ok else "FAIL")
	get_tree().quit(0 if ok else 1)
