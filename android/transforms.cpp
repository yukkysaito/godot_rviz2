#include "transforms.hpp"

#include "view_frame.hpp"

#include <tf2/buffer_core.hpp>

#include <mutex>

namespace
{
tf2::BufferCore buffer;
std::mutex origin_mutex;
std::optional<Eigen::Vector3d> origin;
}  // namespace

void mobile::reset_transforms()
{
  buffer.clear();
  std::lock_guard lock(origin_mutex);
  origin.reset();
}

void mobile::add_transform(const geometry_msgs::msg::TransformStamped & transform, bool fixed)
{
  buffer.setTransform(transform, "dds", fixed);
}

std::optional<geometry_msgs::msg::Transform> mobile::lookup(
  const std::string & from, const std::string & to, const builtin_interfaces::msg::Time & stamp)
{
  const tf2::TimePoint time(
    std::chrono::seconds(stamp.sec) + std::chrono::nanoseconds(stamp.nanosec));
  try {
    if (buffer.canTransform(to, from, time))
      return buffer.lookupTransform(to, from, time).transform;
  } catch (const tf2::TransformException &) {
    // The cache can advance between the availability check and the lookup.
  }
  return std::nullopt;
}

Eigen::Vector3d map_origin::get()
{
  std::lock_guard lock(origin_mutex);
  return origin.value_or(Eigen::Vector3d::Zero());
}

bool map_origin::is_set()
{
  std::lock_guard lock(origin_mutex);
  return origin.has_value();
}

void map_origin::resolve(const std::function<Eigen::Vector3d()> & middle)
{
  if (is_set()) return;
  const auto viewer = mobile::lookup("viewer", kMapFrame);
  const auto candidate =
    viewer ? Eigen::Vector3d(viewer->translation.x, viewer->translation.y, viewer->translation.z)
           : middle();
  std::lock_guard lock(origin_mutex);
  if (!origin) origin = candidate;
}
