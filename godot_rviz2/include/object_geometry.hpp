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
#include "view_frame.hpp"
#include "geometry_msgs/msg/polygon.hpp"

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
