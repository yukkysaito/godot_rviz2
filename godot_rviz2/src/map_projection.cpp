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

#include "map_projection.hpp"

void MapProjection::_bind_methods()
{
  ClassDB::bind_method(D_METHOD("is_available"), &MapProjection::is_available);
  ClassDB::bind_method(D_METHOD("get_revision"), &MapProjection::get_revision);
  ClassDB::bind_method(D_METHOD("to_lat_lon", "position"), &MapProjection::to_lat_lon);
  ClassDB::bind_method(
    D_METHOD("from_lat_lon", "latitude", "longitude"), &MapProjection::from_lat_lon);
  TOPIC_SUBSCRIBER_BIND_METHODS(MapProjection);
}

const std::optional<MapProjection::Origin> & MapProjection::get_origin()
{
  if (!has_new()) return origin_;
  const auto last_msg = get_last_msg();
  set_old();
  origin_.reset();
  ++revision_;
  if (!last_msg) return origin_;

  origin_ = map_coordinates::make_origin(*last_msg.value());
#ifdef __ANDROID__
  UtilityFunctions::print("OSM projection: ", String::utf8(last_msg.value()->projector_type.c_str()),
                          " available=", origin_.has_value());
#endif
  return origin_;
}

bool MapProjection::is_available() { return get_origin().has_value(); }

int64_t MapProjection::get_revision()
{
  get_origin();
  // Positions in Godot's coordinates also change when the origin of the view is set
  if (map_origin::is_set() != view_origin_set_) {
    view_origin_set_ = map_origin::is_set();
    ++revision_;
  }
  return revision_;
}

Vector2 MapProjection::to_lat_lon(const Vector3 & position)
{
  const auto & origin = get_origin();
  if (!origin) return Vector2();

  const Eigen::Vector3d map_position = ViewFrame(kMapFrame).from_godot(position);
  auto ll = map_coordinates::reverse(*origin, map_position.x(), map_position.y());
  return ll ? Vector2(ll->first, ll->second) : Vector2();
}

Vector3 MapProjection::from_lat_lon(double latitude, double longitude)
{
  const auto & origin = get_origin();
  if (!origin) return Vector3();

  auto xy = map_coordinates::forward(*origin, latitude, longitude);
  if (!xy) return Vector3();
  Vector3 position = ViewFrame(kMapFrame).to_godot(Eigen::Vector3d(xy->first, xy->second, 0.0));
  position.y = 0.0f;
  return position;
}
