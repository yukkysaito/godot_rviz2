#pragma once
#include <godot_cpp/variant/utility_functions.hpp>
#include <rclcpp/rclcpp.hpp>

#include <autoware_map_msgs/srv/get_partial_point_cloud_map.hpp>

#include <chrono>
#include <cmath>
#include <functional>

// Keep a bounded window on large maps. Requests and responses run on the
// reader executor. Feed the same PointCloud reader used for a latched map.
namespace mobile
{
using CloudMsg = sensor_msgs::msg::PointCloud2;
inline std::function<void(CloudMsg::ConstSharedPtr)> deliver_partial;
inline bool partial_map = false;

class PartialCloud
{
  using Service = autoware_map_msgs::srv::GetPartialPointCloudMap;
  using Clock = std::chrono::steady_clock;
  rclcpp::Client<Service>::SharedPtr client;
  Clock::time_point retry{};
  double x = 0, y = 0;
  bool loaded = false, pending = false;
  double radius = 120.0;

  static CloudMsg::SharedPtr merge(const Service::Response & response)
  {
    auto result = std::make_shared<CloudMsg>();
    result->header = response.header;
    if (!result->header.frame_id.empty() && result->header.frame_id != "map") return {};
    result->header.frame_id = "map";
    result->height = 1;
    for (const auto & cell : response.new_pointcloud_with_ids) {
      const auto & part = cell.pointcloud;
      if (!part.width || !part.height) continue;
      if (
        part.is_bigendian || !part.point_step ||
        uint64_t(part.width) * part.point_step != part.row_step ||
        uint64_t(part.row_step) * part.height != part.data.size() ||
        part.data.size() + result->data.size() > 64 * 1024 * 1024)
        return {};
      if (result->fields.empty()) {
        result->fields = part.fields;
        result->point_step = part.point_step;
      }
      if (part.fields != result->fields || part.point_step != result->point_step) return {};
      result->data.insert(result->data.end(), part.data.begin(), part.data.end());
    }
    if (!result->point_step) return {};
    result->row_step = result->data.size();
    result->width = result->row_step / result->point_step;
    return result;
  }

public:
  void set_radius(double value)
  {
    if (!std::isfinite(value) || value < 10.0 || value > 500.0)
      throw std::invalid_argument("Partial map radius must be between 10 and 500 metres");
    radius = value;
  }
  void update(rclcpp::Node & node, double px, double py)
  {
    if (!partial_map || !deliver_partial || !std::isfinite(px) || !std::isfinite(py)) return;
    auto now = Clock::now();
    if (now < retry) return;
    if (!client) client = node.create_client<Service>("/map/get_partial_pointcloud_map");
    if (pending) {
      client->prune_pending_requests();
      pending = false;
    }
    if (loaded && std::hypot(px - x, py - y) < radius / 3) return;
    retry = now + std::chrono::seconds(2);
    if (!client->service_is_ready()) return;
    auto request = std::make_shared<Service::Request>();
    request->area.center_x = px;
    request->area.center_y = py;
    request->area.radius = radius;
    client->async_send_request(
      request, [this, px, py](rclcpp::Client<Service>::SharedFuture future) {
        pending = false;
        retry = Clock::now() + std::chrono::seconds(2);
        auto cloud = merge(*future.get());
        if (!cloud || !deliver_partial) return;
        godot::UtilityFunctions::print("Partial map points: ", cloud->width);
        deliver_partial(cloud);
        x = px;
        y = py;
        loaded = true;
      });
    pending = true;
    retry = now + std::chrono::seconds(25);
  }
};
}  // namespace mobile
