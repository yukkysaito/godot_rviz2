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

#pragma once
#include "object_geometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "autoware_perception_msgs/msg/shape.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform.hpp"
#include <optional>

/**
 * @brief Retrieves a transformation from the TF2 buffer without waiting.
 *
 * @param tf_buffer The TF2 buffer to retrieve the transformation from.
 * @param source_frame_id The source frame ID for the transformation.
 * @param target_frame_id The target frame ID for the transformation.
 * @param time The specific time at which to retrieve the transformation.
 * @return std::optional<geometry_msgs::msg::Transform> The transformation, if found.
 */
std::optional<geometry_msgs::msg::Transform> get_transform(
  const tf2_ros::Buffer & tf_buffer, const std::string & source_frame_id,
  const std::string & target_frame_id, const rclcpp::Time & time);
