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
#include "view_coordinates.hpp"

#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/vector3.hpp"

#include <functional>
#include <string>
#include <vector>
#define EIGEN_MPL2_ONLY
#include <Eigen/Core>
#include <Eigen/Geometry>

/**
 * @brief Creates a dictionary representing a point.
 *
 * This method calculates the rotated offset and normal for a given position and quaternion,
 * and then converts these to a Godot-friendly format.
 *
 * @param quat Quaternion representing the orientation
 * @param position Position vector
 * @param width_offset Offset applied to the width
 * @return A Dictionary containing position and normal
 */
Dictionary create_offset_point_dict(
  const Eigen::Quaternionf & quat, const Eigen::Vector3f & position, const float width_offset);

/**
 * @brief Converts a Godot String to a standard string.
 *
 * @param godot_s The Godot String.
 * @return std::string A standard string.
 */
inline std::string to_std(const String & godot_s) { return godot_s.utf8().get_data(); }

inline Vector3 ros2_to_godot(const geometry_msgs::msg::Point & p)
{
  return ros2_to_godot(p.x, p.y, p.z);
}

inline Vector3 ros2_to_godot(const geometry_msgs::msg::Vector3 & p)
{
  return ros2_to_godot(p.x, p.y, p.z);
}

inline Vector3 ros2_to_godot(const Eigen::Vector3f & p)
{
  return ros2_to_godot(p.x(), p.y(), p.z());
}

/// The map frame, in which Autoware's maps and most of its messages are.
inline constexpr char kMapFrame[] = "map";

/**
 * @brief The origin of Godot's coordinates in the map frame: the "viewer" frame.
 *
 * Map coordinates are large (tens of kilometers), where a float only has steps of several
 * millimeters, so that moving things (the ego vehicle, objects) would jitter from frame to frame.
 * Godot's coordinates are therefore relative to the viewer frame, which autoware_map_tf_generator
 * puts in the middle of the map. The first map sets the origin (see resolve()), which then stays
 * for the whole session: positions converted before that are in map coordinates.
 */
namespace map_origin
{
/**
 * @brief The origin [map frame], zero while it is not set.
 */
Eigen::Vector3d get();

/**
 * @brief Sets the origin if it is not set yet: to the viewer frame if TF has it, otherwise to
 * middle(), the middle of the map (where autoware_map_tf_generator puts the viewer frame).
 * Called with each map, before its geometry is built. Thread safe.
 */
void resolve(const std::function<Eigen::Vector3d()> & middle);

/// True once the origin is set.
bool is_set();
}  // namespace map_origin

/**
 * @brief Converts positions in a frame to Godot's coordinates.
 *
 * Positions in the map frame are taken relative to map_origin, in double before they become float.
 * An empty frame_id is taken as the map frame, as it was before frames were told apart; positions
 * in other frames are converted as they are. Directions, sizes and rotations are not positions:
 * convert them with ros2_to_godot().
 */
class ViewFrame
{
public:
  explicit ViewFrame(const std::string & frame_id)
  : offset_(frame_id.empty() || frame_id == kMapFrame ? map_origin::get() : Eigen::Vector3d::Zero())
  {
  }

  /// Relative to the view, in ROS axes (for geometry that is built in ROS axes)
  Eigen::Vector3d to_view(const Eigen::Vector3d & p) const { return p - offset_; }
  Eigen::Vector3d to_view(const geometry_msgs::msg::Point & p) const
  {
    return to_view(Eigen::Vector3d(p.x, p.y, p.z));
  }
  Eigen::Vector3d to_view(const geometry_msgs::msg::Vector3 & p) const
  {
    return to_view(Eigen::Vector3d(p.x, p.y, p.z));
  }

  /// In Godot's coordinates
  template <class PointT>
  Vector3 to_godot(const PointT & p) const
  {
    const Eigen::Vector3d v = to_view(p);
    return ros2_to_godot(v.x(), v.y(), v.z());
  }

  /// From Godot's coordinates back to this frame (the inverse of to_godot())
  Eigen::Vector3d from_godot(const Vector3 & p) const
  {
    return Eigen::Vector3d(p.x, -p.z, p.y) + offset_;
  }

private:
  Eigen::Vector3d offset_;
};

/**
 * @brief A strip of width [m] along line (positions in view's frame), as a triangle strip of
 * point dictionaries (see create_offset_point_dict()). Empty for a line of fewer than 2 points.
 */
Array calculate_line_as_triangle_strip(
  const std::vector<geometry_msgs::msg::Point> & line, float width, const ViewFrame & view);
