#include "../godot_rviz2/include/view_coordinates.hpp"

#include <algorithm>
#include "wire.h"

#include <dds/dds.h>
#include <godot_cpp/classes/ref_counted.hpp>
#include <godot_cpp/godot.hpp>
#include <godot_cpp/variant/utility_functions.hpp>

#include <cmath>
#include <cstring>

using PathMsg = autoware_planning_msgs_msg_dds__Trajectory_;
using Cloud = sensor_msgs_msg_dds__PointCloud2_;

using namespace godot;
class MobileDDS : public RefCounted
{
  GDCLASS(MobileDDS, RefCounted)
  dds_entity_t participant{}, path{}, chatter{}, speed{}, cloud{};
  PathMsg * sample = nullptr;

  dds_entity_t subscribe(const dds_topic_descriptor_t & desc, String topic)
  {
    auto t =
      dds_create_topic(participant, &desc, ("rt" + topic).utf8().get_data(), nullptr, nullptr);
    if (t < 0) return t;
    auto q = dds_create_qos();
    dds_qset_reliability(q, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(q, DDS_HISTORY_KEEP_LAST, 1);
    auto r = dds_create_reader(participant, t, q, nullptr);
    dds_delete_qos(q);
    return r;
  }

  template <typename T>
  static T * take(dds_entity_t reader)
  {
    if (reader <= 0) return nullptr;
    void * p = nullptr;
    dds_sample_info_t info;
    if (dds_take(reader, &p, &info, 1, 1) != 1) return nullptr;
    if (info.valid_data) return static_cast<T *>(p);
    dds_return_loan(reader, &p, 1);
    return nullptr;
  }
  template <typename T>
  static void release(dds_entity_t reader, T * p)
  {
    void * loan = p;
    dds_return_loan(reader, &loan, 1);
  }

protected:
  static void _bind_methods()
  {
    ClassDB::bind_method(
      D_METHOD("start", "domain", "topic", "config", "cloud_topic"), &MobileDDS::start);
    ClassDB::bind_method(D_METHOD("has_new"), &MobileDDS::has_new);
    ClassDB::bind_method(D_METHOD("set_old"), &MobileDDS::set_old);
    ClassDB::bind_method(D_METHOD("get_trajectory_triangle_strip", "width"), &MobileDDS::strip);
    ClassDB::bind_method(D_METHOD("poll"), &MobileDDS::poll);
  }

public:
  ~MobileDDS()
  {
    set_old();
    if (participant > 0) dds_delete(participant);
  }
  int start(int domain, String topic, String config, String cloud_topic)
  {
    if (participant || domain < 0 || domain > 232) return -1;
    if (!config.is_empty()) setenv("CYCLONEDDS_URI", config.utf8().get_data(), 1);
    participant = dds_create_participant(domain, nullptr, nullptr);
    if (participant < 0) return participant;
    path = subscribe(autoware_planning_msgs_msg_dds__Trajectory__desc, topic);
    chatter = subscribe(std_msgs_msg_dds__String__desc, "/chatter");
    speed = subscribe(
      autoware_vehicle_msgs_msg_dds__VelocityReport__desc, "/vehicle/status/velocity_status");
    if (!cloud_topic.is_empty())
      cloud = subscribe(sensor_msgs_msg_dds__PointCloud2__desc, cloud_topic);
    return std::min({path, chatter, speed, cloud});
  }
  bool has_new()
  {
    if (!sample) sample = take<PathMsg>(path);
    return sample != nullptr;
  }
  void set_old()
  {
    if (sample) release(path, sample);
    sample = nullptr;
  }
  Array strip(float width)
  {
    Array out;
    if (!sample || !sample->points._length) return out;
    const auto & points = sample->points;
    const auto & origin = points._buffer[0].pose.position;

    auto count = points._length;
    for (uint32_t i = 0; i < count; ++i) {
      const auto & p = points._buffer[i];
      const auto & v = p.pose.position;
      const auto & r = p.pose.orientation;
      const auto pos = ros2_to_godot(v.x - origin.x, v.y - origin.y, v.z - origin.z);
      const auto local = Basis::from_euler(ros2_to_godot_rotation(r.x, r.y, r.z, r.w));
      for (int side : {1, -1}) {
        Dictionary d;
        d["position"] = pos + local.xform(Vector3(0, 0, side * width / 2));
        d["normal"] = local.xform(Vector3(0, 1, 0));
        d["velocity"] = p.longitudinal_velocity_mps;
        out.append(d);
      }
    }
    return out;
  }
  // Only display base_link, little-endian FLOAT32 xyz without a TF tree.
  PackedVector3Array vertices(const Cloud & c)
  {
    PackedVector3Array result;
    auto bytes = c.data._length;
    auto fields = c.fields._length;
    auto data = c.data._buffer;
    auto field = c.fields._buffer;
    if (
      std::string_view(c.header.frame_id) != "base_link" || c.is_bigendian || c.point_step < 4 ||
      uint64_t(c.width) * c.point_step > c.row_step || uint64_t(c.height) * c.row_step > bytes ||
      !c.width)
      return result;
    uint32_t offsets[3]{}, mask = 0;
    for (uint32_t i = 0; i < fields; ++i) {
      const auto & f = field[i];
      if (f.datatype != 7 || f.offset > c.point_step - 4 || std::string_view(f.name).size() != 1)
        continue;
      int k = f.name[0] - 'x';
      if (k >= 0 && k < 3) {
        offsets[k] = f.offset;
        mask |= 1 << k;
      }
    }
    if (mask != 7) return result;
    uint64_t n = uint64_t(c.width) * c.height;
    for (uint64_t i = 0; i < n; i += 1 + n / 50000) {
      auto p = data + i / c.width * c.row_step + i % c.width * c.point_step;
      float xyz[3];
      for (int j = 0; j < 3; ++j) memcpy(&xyz[j], p + offsets[j], 4);
      Vector3 v = ros2_to_godot(xyz[0], xyz[1], xyz[2]);
      if (v.is_finite()) result.append(v);
    }
    return result;
  }
  Dictionary poll()
  {
    Dictionary result;
    if (auto p = take<std_msgs_msg_dds__String_>(chatter)) {
      result["chatter"] = String::utf8(p->data);
      release(chatter, p);
    }
    if (auto p = take<autoware_vehicle_msgs_msg_dds__VelocityReport_>(speed)) {
      result["speed"] = p->longitudinal_velocity;
      release(speed, p);
    }
    if (auto p = take<Cloud>(cloud)) {
      result["cloud"] = vertices(*p);
      release(cloud, p);
    }
    return result;
  }
};

extern "C" GDExtensionBool GDE_EXPORT mobile_init(
  GDExtensionInterfaceGetProcAddress proc, GDExtensionClassLibraryPtr lib,
  GDExtensionInitialization * init)
{
  GDExtensionBinding::InitObject obj(proc, lib, init);
  obj.register_initializer([](ModuleInitializationLevel level) {
    if (level == MODULE_INITIALIZATION_LEVEL_SCENE) GDREGISTER_CLASS(MobileDDS);
  });
  obj.register_terminator([](ModuleInitializationLevel) {});
  obj.set_minimum_library_initialization_level(MODULE_INITIALIZATION_LEVEL_SCENE);
  return obj.init();
}
