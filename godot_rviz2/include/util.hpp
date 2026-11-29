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
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "autoware_perception_msgs/msg/shape.hpp"
#include "geometry_msgs/msg/polygon.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/transform.hpp"

#include <functional>
#include <optional>
#include <string>

#define EIGEN_MPL2_ONLY
#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>

/**
 * @brief Determines if a 2D polygon is defined in a clockwise manner.
 *
 * @param polygon_2d The 2D polygon to check.
 * @return True if the polygon is clockwise, false otherwise (also with fewer than 3 points).
 */
bool is_clockwise(const std::vector<Vector2> & polygon_2d);

/**
 * @brief Inverts the order of vertices in a 2D polygon to change its winding.
 *
 * @param polygon_2d The 2D polygon to invert.
 * @return A new polygon with vertices in the inverse order.
 */
std::vector<Vector2> inverse_clockwise(const std::vector<Vector2> & polygon_2d);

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

/**
 * @brief Converts a Godot String to a standard string.
 *
 * @param godot_s The Godot String.
 * @return std::string A standard string.
 */
inline std::string to_std(const String & godot_s) { return godot_s.utf8().get_data(); }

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

/**
 * @brief Calculates the cross product of two Eigen::Vector3f vectors.
 *
 * @param a The first vector.
 * @param b The second vector.
 * @return Eigen::Vector3f The cross product.
 */
Eigen::Vector3f cross_product(const Eigen::Vector3f & a, const Eigen::Vector3f & b);

/**
 * @brief Generates a 3D bounding box.
 *
 * @param width The width of the bounding box.
 * @param height The height of the bounding box.
 * @param length The length of the bounding box.
 * @param translation The translation component of the bounding box's transformation.
 * @param quaternion The rotation component of the bounding box's transformation.
 * @param vertices Output vector of vertices defining the bounding box.
 * @param normals Output vector of normals for each vertex.
 */
void generate_boundingbox3d(
  float width, float length, float height, const Eigen::Translation3f & translation,
  const Eigen::Quaternionf & quaternion, std::vector<Vector3> & vertices,
  std::vector<Vector3> & normals);

/**
 * @brief Generates a 3D cylinder.
 *
 * @param radius The radius of the cylinder.
 * @param height The height of the cylinder.
 * @param translation The translation component of the cylinder's transformation.
 * @param quaternion The rotation component of the cylinder's transformation.
 * @param vertices Output vector of vertices defining the cylinder.
 * @param normals Output vector of normals for each vertex.
 */
void generate_cylinder3d(
  float radius, float height, const Eigen::Translation3f & translation,
  const Eigen::Quaternionf & quaternion, std::vector<Vector3> & vertices,
  std::vector<Vector3> & normals);

/**
 * @brief Generates a 3D polygon from a 2D polygon and a height.
 *
 * @param polygon_2d The 2D polygon to extrude.
 * @param height The height of the extrusion.
 * @param translation The translation component of the polygon's transformation.
 * @param quaternion The rotation component of the polygon's transformation.
 * @param vertices Output vector of vertices defining the 3D polygon.
 * @param normals Output vector of normals for each vertex.
 */
void generate_polygon3d(
  const geometry_msgs::msg::Polygon & polygon_2d, float height,
  const Eigen::Translation3f & translation, const Eigen::Quaternionf & quaternion,
  std::vector<Vector3> & vertices, std::vector<Vector3> & normals);

/**
 * @brief Overload of generate_polygon3d for a vector of Vector2.
 *
 * @param polygon_2d The 2D polygon defined by a vector of Vector2 to extrude.
 * @param height The height of the extrusion.
 * @param translation The translation component of the polygon's transformation.
 * @param quaternion The rotation component of the polygon's transformation.
 * @param vertices Output vector of vertices defining the 3D polygon.
 * @param normals Output vector of normals for each vertex.
 */
void generate_polygon3d(
  const std::vector<Vector2> & polygon_2d, float height, const Eigen::Translation3f & translation,
  const Eigen::Quaternionf & quaternion, std::vector<Vector3> & vertices,
  std::vector<Vector3> & normals);
