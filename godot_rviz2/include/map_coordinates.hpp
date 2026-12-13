//
//  Copyright 2026 Yukihiro Saito. All rights reserved.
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

#include <GeographicLib/MGRS.hpp>
#include <GeographicLib/TransverseMercator.hpp>
#include <GeographicLib/UTMUPS.hpp>

#include <autoware_map_msgs/msg/map_projector_info.hpp>

#include <optional>
#include <string>
#include <utility>

// Geographic conversion shared by the desktop and Android views. Coordinates
// here are in the ROS map frame (metres), independent of the rendering origin.
namespace map_coordinates
{
using ProjectorInfo = autoware_map_msgs::msg::MapProjectorInfo;
// Origin of the map frame in its UTM zone, or in the transverse Mercator projection
struct Origin
{
  std::string type;
  int zone = 0;
  bool northp = true;
  double easting = 0.0;
  double northing = 0.0;
  double central_meridian = 0.0;
  double scale_factor = 1.0;
};

inline std::optional<Origin> make_origin(const ProjectorInfo & info)
{
  Origin origin;
  origin.type = info.projector_type;
  try {
    if (info.projector_type == ProjectorInfo::MGRS) {
      // The map frame starts at the corner of the MGRS grid square
      int precision = 0;
      GeographicLib::MGRS::Reverse(
        info.mgrs_grid, origin.zone, origin.northp, origin.easting, origin.northing, precision,
        false);
    } else if (info.projector_type == ProjectorInfo::LOCAL_CARTESIAN_UTM) {
      double gamma = 0.0;
      double k = 0.0;
      GeographicLib::UTMUPS::Forward(
        info.map_origin.latitude, info.map_origin.longitude, origin.zone, origin.northp,
        origin.easting, origin.northing, gamma, k);
    } else if (info.projector_type == ProjectorInfo::TRANSVERSE_MERCATOR) {
      origin.central_meridian = info.map_origin.longitude;
      origin.scale_factor = info.scale_factor > 0.0 ? info.scale_factor : 0.9996;
      const GeographicLib::TransverseMercator projection(
        GeographicLib::Constants::WGS84_a(), GeographicLib::Constants::WGS84_f(),
        origin.scale_factor);
      projection.Forward(
        origin.central_meridian, info.map_origin.latitude, info.map_origin.longitude,
        origin.easting, origin.northing);
    } else {
      return std::nullopt;  // local maps have no geographic position
    }
  } catch (const GeographicLib::GeographicErr &) {
    return std::nullopt;
  }
  return origin;
}

inline std::optional<std::pair<double, double>> reverse(
  const Origin & base, double east, double north)
{
  const auto * origin = &base;
  const double x = origin->easting + east;
  const double y = origin->northing + north;
  double latitude = 0.0;
  double longitude = 0.0;
  if (origin->type == ProjectorInfo::TRANSVERSE_MERCATOR) {
    const GeographicLib::TransverseMercator projection(
      GeographicLib::Constants::WGS84_a(), GeographicLib::Constants::WGS84_f(),
      origin->scale_factor);
    projection.Reverse(origin->central_meridian, x, y, latitude, longitude);
  } else {
    try {
      GeographicLib::UTMUPS::Reverse(origin->zone, origin->northp, x, y, latitude, longitude);
    } catch (const GeographicLib::GeographicErr &) {  // far outside the zone
      return std::nullopt;
    }
  }
  return std::make_pair(latitude, longitude);
}

inline std::optional<std::pair<double, double>> forward(
  const Origin & base, double latitude, double longitude)
{
  const auto * origin = &base;
  double x = 0.0;
  double y = 0.0;
  if (origin->type == ProjectorInfo::TRANSVERSE_MERCATOR) {
    const GeographicLib::TransverseMercator projection(
      GeographicLib::Constants::WGS84_a(), GeographicLib::Constants::WGS84_f(),
      origin->scale_factor);
    projection.Forward(origin->central_meridian, latitude, longitude, x, y);
  } else {
    // In the map's UTM zone, also for positions beyond it
    int zone = 0;
    bool northp = true;
    double gamma = 0.0;
    double k = 0.0;
    try {
      GeographicLib::UTMUPS::Forward(
        latitude, longitude, zone, northp, x, y, gamma, k, origin->zone);
    } catch (const GeographicLib::GeographicErr &) {  // far outside the zone
      return std::nullopt;
    }
  }
  return std::make_pair(x - origin->easting, y - origin->northing);
}
}  // namespace map_coordinates
