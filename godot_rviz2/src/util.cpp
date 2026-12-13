//
//  Copyright 2022 Yukihiro Saito. All rights reserved.
//
//  Licensed under the Apache License, Version 2.0 (the "License");
//  you may not use this file except in compliance with the License.
//  You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
//  Unless required by applicable law or agreed to in writing, software
//  distributed under the License is distributed on an "AS IS" BASIS,
//  WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
//  See the License for the specific language governing permissions and
//  limitations under the License.
//

//
// Copyright 2022 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//

#include "util.hpp"

#include "godot_rviz2.hpp"

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>

#include <atomic>
#include <mutex>

std::optional<geometry_msgs::msg::Transform> get_transform(
  const tf2_ros::Buffer & tf_buffer, const std::string & source_frame_id,
  const std::string & target_frame_id, const rclcpp::Time & time)
{
  // Do not wait for the transform: this is called from the render loop, and the TF listener
  // fills the buffer on its own thread, so waiting only blocks the frame while TF is unavailable.
  try {
    if (!tf_buffer.canTransform(target_frame_id, source_frame_id, time)) return std::nullopt;
    return tf_buffer.lookupTransform(target_frame_id, source_frame_id, time).transform;
  } catch (...) {
    return std::nullopt;
  }
}

namespace map_origin
{
namespace
{
std::mutex mutex;  // for resolve()
std::atomic<bool> is_origin_set{false};
Eigen::Vector3d origin = Eigen::Vector3d::Zero();  // written once, before is_origin_set
}  // namespace

bool is_set() { return is_origin_set.load(std::memory_order_acquire); }

Eigen::Vector3d get() { return is_set() ? origin : Eigen::Vector3d::Zero(); }

void resolve(const std::function<Eigen::Vector3d()> & middle)
{
  if (is_set()) return;
  std::lock_guard<std::mutex> lock(mutex);
  if (is_set()) return;
  const auto viewer = get_transform(
    *GodotRviz2::get_instance().get_tf_buffer(), "viewer", kMapFrame, rclcpp::Time(0));
  origin = viewer
             ? Eigen::Vector3d(viewer->translation.x, viewer->translation.y, viewer->translation.z)
             : middle();
  is_origin_set.store(true, std::memory_order_release);
  RCLCPP_INFO(
    rclcpp::get_logger("godot_rviz2"), "Origin of the view: (%.3f, %.3f, %.3f) in the map, %s",
    origin.x(), origin.y(), origin.z(), viewer ? "the viewer frame" : "the middle of the map");
}
}  // namespace map_origin
