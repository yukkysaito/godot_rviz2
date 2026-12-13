// Platform bootstrap for the shared Godot project. Desktop and Android compile
// the same topic readers. This unit owns Android's ROS context and TF listeners.
#include "android_subscriptions.hpp"
#include "behavior_path.hpp"
#include "change_operation_mode_client.hpp"
#include "ego_pose.hpp"
#include "navigation_state.hpp"
#include "operation_mode_state.hpp"
#include "parameter.hpp"
#include "pointcloud.hpp"
#include "route.hpp"
#include "steering_report.hpp"
#include "trajectory.hpp"
#include "vehicle_status.hpp"
#include "velocity_report.hpp"
#ifdef WITH_LANELET
#include "map_projection.hpp"
#include "vector_map.hpp"
#endif
#ifdef WITH_PERCEPTION
#include "dynamic_objects.hpp"
#include "traffic_lights.hpp"
#endif
#include <godot_cpp/classes/config_file.hpp>
#include <godot_cpp/classes/file_access.hpp>
#include <godot_cpp/godot.hpp>

#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>


namespace mobile
{
class GodotRviz2Spinner : public RefCounted
{
  GDCLASS(GodotRviz2Spinner, RefCounted)
  using TF = tf2_msgs::msg::TFMessage;
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor;
  rclcpp::Subscription<TF>::SharedPtr dynamic_tf, static_tf;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr chatter;
#ifdef WITH_LANELET
  PartialCloud partial;
#endif

  static void _bind_methods()
  {
    ClassDB::bind_method(D_METHOD("spin_some"), &GodotRviz2Spinner::spin_some);
    ClassDB::bind_method(D_METHOD("is_shutdown"), &GodotRviz2Spinner::is_shutdown);
  }
  void start()
  {
    Ref<ConfigFile> cfg;
    cfg.instantiate();
    cfg->load("res://addons/godot_rviz2/android/dds.cfg");
    if (FileAccess::file_exists("user://dds.cfg")) cfg->load("user://dds.cfg");
    receive_map_cloud = cfg->get_value("ros", "pointcloud_map", false);
#ifdef WITH_LANELET
    partial.set_radius(cfg->get_value("ros", "partial_map_radius", 120.0));
    partial_map = !receive_map_cloud && bool(cfg->get_value("ros", "partial_map", false));
#endif
    trajectory_topic = to_std(cfg->get_value("ros", "topic", "/planning/trajectory"));
    obstacle_cloud =
      to_std(cfg->get_value("ros", "cloud", "/perception/obstacle_segmentation/pointcloud"));
    const String xml = cfg->get_value("ros", "xml", "");
    if (!xml.is_empty()) setenv("CYCLONEDDS_URI", xml.utf8().get_data(), 1);
    int domain = cfg->get_value("ros", "domain", 0);
    if (domain < 0 || domain > 232) throw std::invalid_argument("Invalid ROS domain");
    reset_transforms();
    context = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init;
    init.set_domain_id(domain);
    context->init(0, nullptr, init);
    rclcpp::NodeOptions options;
    options.context(context)
      .start_parameter_services(false)
      .start_parameter_event_publisher(false)
      .enable_rosout(false);
    node = std::make_shared<rclcpp::Node>("godot_android_viewer", options);
    rclcpp::ExecutorOptions exec_options;
    exec_options.context = context;
    executor = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(exec_options);
    executor->add_node(node);
    dynamic_tf = node->create_subscription<TF>(
      "/tf", rclcpp::SensorDataQoS().keep_last(100), [](const TF & msg) {
        for (const auto & t : msg.transforms) add_transform(t, false);
      });
    static_tf = node->create_subscription<TF>(
      "/tf_static", rclcpp::QoS(100).transient_local(), [](const TF & msg) {
        for (const auto & t : msg.transforms) add_transform(t, true);
      });
    chatter = node->create_subscription<std_msgs::msg::String>(
      "/chatter", rclcpp::SensorDataQoS().keep_last(1), [this](const std_msgs::msg::String &) {
        UtilityFunctions::print("Chatter received");
        chatter.reset();
      });
    subscription_node = node;
    UtilityFunctions::print("rclcpp ready");
  }

public:
  ~GodotRviz2Spinner()
  {
#ifdef WITH_LANELET
    if (node && subscription_node.lock() == node) deliver_partial = {};
#endif
  }
  void spin_some()
  {
    if (context) return;
    try {
      start();
    } catch (const std::exception & e) {
      UtilityFunctions::printerr(e.what());
    }
  }
  bool is_shutdown()
  {
    try {
      if (executor) executor->spin_some();
#ifdef WITH_LANELET
      if (partial_map && node && map_origin::is_set()) {
        const auto ego = lookup("base_link", kMapFrame);
        if (ego) partial.update(*node, ego->translation.x, ego->translation.y);
      }
#endif
    } catch (const std::exception & e) {
      UtilityFunctions::printerr(e.what());
    }
    return false;
  }
};

#if !defined(WITH_LANELET) || !defined(WITH_PERCEPTION)
#define METHOD(T, M) ClassDB::bind_method(D_METHOD(#M), &T::M)
class AndroidReader : public RefCounted
{
  GDCLASS(AndroidReader, RefCounted)
  static void _bind_methods()
  {
    METHOD(AndroidReader, subscribe);
    METHOD(AndroidReader, has_new);
    METHOD(AndroidReader, set_old);
    METHOD(AndroidReader, get_publisher_count);
  }

public:
  void subscribe(String, bool) {}
  bool has_new() { return false; }
  void set_old() {}
  int64_t get_publisher_count() { return 0; }
};
#ifndef WITH_LANELET
class VectorMap : public AndroidReader
{
  GDCLASS(VectorMap, AndroidReader)
  static void _bind_methods()
  {
    METHOD(VectorMap, is_build_done);
    METHOD(VectorMap, take_build_result);
    METHOD(VectorMap, start_build);
    METHOD(VectorMap, get_centerline);
  }

public:
  bool start_build(Array, double) { return false; }
  bool is_build_done() { return false; }
  PackedVector3Array get_centerline(PackedInt64Array) { return {}; }
  Dictionary take_build_result() { return {}; }
};

class MapProjection : public AndroidReader
{
  GDCLASS(MapProjection, AndroidReader)
  static void _bind_methods()
  {
    METHOD(MapProjection, is_available);
    METHOD(MapProjection, get_revision);
    METHOD(MapProjection, to_lat_lon);
    METHOD(MapProjection, from_lat_lon);
  }

public:
  bool is_available() { return false; }
  int get_revision() { return 0; }
  Vector2 to_lat_lon(Vector3) { return {}; }
  Vector3 from_lat_lon(double, double) { return {}; }
};
#endif
#ifndef WITH_PERCEPTION
class DynamicObjects : public AndroidReader
{
  GDCLASS(DynamicObjects, AndroidReader)
  static void _bind_methods()
  {
    METHOD(DynamicObjects, get_dynamic_object_list);
    METHOD(DynamicObjects, get_triangle_list);
    METHOD(DynamicObjects, get_unknown_object_triangle_list);
  }

public:
  Array get_dynamic_object_list(bool) { return {}; }
  Array get_triangle_list(bool) { return {}; }
  Array get_unknown_object_triangle_list() { return {}; }
};

class TrafficLights : public AndroidReader
{
  GDCLASS(TrafficLights, AndroidReader)
  static void _bind_methods()
  {
    METHOD(TrafficLights, get_traffic_light_status);
    METHOD(TrafficLights, get_traffic_light_status_changes);
  }

public:
  Array get_traffic_light_status() { return {}; }
  Array get_traffic_light_status_changes(double) { return {}; }
};
#endif
#undef METHOD
#endif
inline void register_types()
{
#if !defined(WITH_LANELET) || !defined(WITH_PERCEPTION)
  GDREGISTER_CLASS(AndroidReader);
#endif
#include "register_viewer_types.inc"
}
}  // namespace mobile

extern "C" GDExtensionBool GDE_EXPORT godot_rviz2_library_init(
  GDExtensionInterfaceGetProcAddress proc, GDExtensionClassLibraryPtr lib,
  GDExtensionInitialization * init)
{
  GDExtensionBinding::InitObject obj(proc, lib, init);
  obj.register_initializer([](ModuleInitializationLevel level) {
    if (level == MODULE_INITIALIZATION_LEVEL_SCENE) {
      mobile::register_types();
    }
  });
  obj.register_terminator([](ModuleInitializationLevel) {});
  obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
  return obj.init();
}
