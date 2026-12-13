#pragma once
#ifdef WITH_LANELET
#include "partial_cloud.hpp"
#endif
#include "transforms.hpp"
#include "view_frame.hpp"

#include <godot_cpp/variant/utility_functions.hpp>
#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <optional>

// RosBridge starts the spinner before creating any subscriptions.
namespace mobile
{
inline std::weak_ptr<rclcpp::Node> subscription_node;

inline bool receive_map_cloud = false;
inline std::string obstacle_cloud;
inline std::string trajectory_topic;

template <class Message, class Callback>
typename rclcpp::Subscription<Message>::SharedPtr subscribe(
  const std::string & topic, const rclcpp::QoS & qos, Callback callback)
{
  auto node = subscription_node.lock();
  if (!node) return {};
  if (topic == "/map/pointcloud_map") {
#ifdef WITH_LANELET
    if constexpr (std::is_same_v<Message, CloudMsg>) {
      if (partial_map) {
        deliver_partial = std::move(callback);
        return {};
      }
    }
#endif
    if (!receive_map_cloud) return {};
  }
  const auto & name = topic == "/perception/obstacle_segmentation/pointcloud" ? obstacle_cloud
                      : topic == "/planning/trajectory"                       ? trajectory_topic
                                                                              : topic;
  if (name.empty()) return {};
  try {
    return node->create_subscription<Message>(name, qos, std::move(callback));
  } catch (const std::exception & e) {
    godot::UtilityFunctions::printerr(e.what());
    return {};
  }
}
}  // namespace mobile
