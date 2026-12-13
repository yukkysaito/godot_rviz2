#pragma once
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <optional>

namespace mobile
{
void reset_transforms();
void add_transform(const geometry_msgs::msg::TransformStamped & transform, bool fixed);
std::optional<geometry_msgs::msg::Transform> lookup(
  const std::string & from, const std::string & to,
  const builtin_interfaces::msg::Time & stamp = builtin_interfaces::msg::Time{});
}  // namespace mobile
