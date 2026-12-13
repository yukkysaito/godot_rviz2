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
#include "godot_api.hpp"

/**
 * @brief Converts ROS 2 coordinates to Godot's coordinate system.
 *
 * @param x The x-coordinate in ROS 2.
 * @param y The y-coordinate in ROS 2.
 * @param z The z-coordinate in ROS 2.
 * @return Vector3 The converted Vector3 in Godot's coordinate system.
 */
inline Vector3 ros2_to_godot(const float & x, const float & y, const float & z)
{
  return Vector3(x, z, -y);
}

inline Vector3 ros2_to_godot(const double & x, const double & y, const double & z)
{
  return ros2_to_godot(static_cast<float>(x), static_cast<float>(y), static_cast<float>(z));
}

/**
 * @brief A ROS orientation as Godot Euler angles, in the order Node3D.rotation and
 * Basis.from_euler use (YXZ). Exact with roll and pitch together too (taking ROS's roll, pitch
 * and yaw as Godot's angles is not: their orders differ). A zero quaternion is no rotation.
 */
inline Vector3 ros2_to_godot_rotation(double x, double y, double z, double w)
{
  // The axes map as positions do (x, y, z) -> (x, z, -y), a proper rotation, so the
  // quaternion's axis does too
  const Quaternion q(x, z, -y, w);
  if (q.length_squared() < 1e-12) return Vector3();
  return Basis(q.normalized()).get_euler(EULER_ORDER_YXZ);
}
