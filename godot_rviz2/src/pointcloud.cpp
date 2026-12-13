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

#include "pointcloud.hpp"

#ifndef __ANDROID__
#include "util.hpp"
#endif

#include "sensor_msgs/msg/point_field.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <iostream>
#include <optional>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{
// The x, y and z of a point cloud's points, read by their index. Checked once: a cloud without
// float x, y and z, or with less data than its size says (a broken publisher), has no points; so
// a malformed message is skipped, rather than read past its end.
class CloudXyz
{
public:
  explicit CloudXyz(const sensor_msgs::msg::PointCloud2 & msg)
  : msg_(msg),
    off_x_(float_field_offset(msg, "x")),
    off_y_(float_field_offset(msg, "y")),
    off_z_(float_field_offset(msg, "z"))
  {
    if (off_x_ < 0 || off_y_ < 0 || off_z_ < 0) return;
    if (msg.is_bigendian || msg.point_step < sizeof(float) ||
        static_cast<size_t>(std::max({off_x_, off_y_, off_z_})) > msg.point_step - sizeof(float) ||
        uint64_t(msg.width) * msg.point_step > msg.row_step ||
        uint64_t(msg.height) * msg.row_step > msg.data.size()) return;
    const size_t points = static_cast<size_t>(msg.width) * msg.height;
    if (points == 0) return;
    // The data must hold the last point too
    const size_t end_of_last = static_cast<size_t>(msg.height - 1) * msg.row_step +
                               static_cast<size_t>(msg.width - 1) * msg.point_step +
                               static_cast<size_t>(std::max({off_x_, off_y_, off_z_})) +
                               sizeof(float);
    if (end_of_last > msg.data.size()) {
      std::cerr << "[godot_rviz2] a point cloud has less data than its size says" << std::endl;
      return;
    }
    count_ = points;
  }

  size_t size() const { return count_; }

  // The i-th point (i < size()), in the message's frame
  Eigen::Vector3d at(size_t i) const
  {
    const size_t row = i / msg_.width;
    const uint8_t * p =
      msg_.data.data() + row * msg_.row_step + (i - row * msg_.width) * msg_.point_step;
    float x, y, z;
    std::memcpy(&x, p + off_x_, sizeof(float));
    std::memcpy(&y, p + off_y_, sizeof(float));
    std::memcpy(&z, p + off_z_, sizeof(float));
    return Eigen::Vector3d(x, y, z);
  }

private:
  static int float_field_offset(const sensor_msgs::msg::PointCloud2 & msg, const std::string & name)
  {
    for (const auto & field : msg.fields) {
      if (field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32) {
        return static_cast<int>(field.offset);
      }
    }
    return -1;
  }

  const sensor_msgs::msg::PointCloud2 & msg_;
  int off_x_, off_y_, off_z_;
  size_t count_ = 0;
};
}  // namespace

void PointCloud::_bind_methods()
{
  // Bind the get_pointcloud method to Godot
  ClassDB::bind_method(D_METHOD("get_pointcloud"), &PointCloud::get_pointcloud);
  ClassDB::bind_method(D_METHOD("get_point_count"), &PointCloud::get_point_count);
  ClassDB::bind_method(
    D_METHOD("start_tiles", "frame_id", "voxel_sizes", "tile_size", "origin"),
    &PointCloud::start_tiles);
  ClassDB::bind_method(D_METHOD("is_tiling"), &PointCloud::is_tiling);
  ClassDB::bind_method(D_METHOD("take_tiles"), &PointCloud::take_tiles);
  ClassDB::bind_method(D_METHOD("get_tile_points", "id", "level"), &PointCloud::get_tile_points);
  TOPIC_SUBSCRIBER_BIND_METHODS(PointCloud);
}

/**
 * @brief The transform of a cloud's points to target_frame at its stamp, if TF has it.
 */
static std::optional<Eigen::Isometry3d> lookup_cloud_transform(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & target_frame)
{
#ifdef __ANDROID__
  const auto found = mobile::lookup(cloud.header.frame_id, target_frame, cloud.header.stamp);
  if (!found) return std::nullopt;
  const auto & t = found->translation;
  const auto & q = found->rotation;
  return Eigen::Translation3d(t.x, t.y, t.z) * Eigen::Quaterniond(q.w, q.x, q.y, q.z);
#else
  rclcpp::Clock clock{RCL_ROS_TIME};
  const auto tf_buffer = GodotRviz2::get_instance().get_tf_buffer();
  try {
    // Do not wait: this runs on the render loop. If the transform for this stamp is not
    // available yet, the cloud is skipped and the next message is used.
    const auto transform =
      tf_buffer->lookupTransform(target_frame, cloud.header.frame_id, cloud.header.stamp).transform;
    const auto & t = transform.translation;
    const auto & q = transform.rotation;
    return Eigen::Translation3d(t.x, t.y, t.z) * Eigen::Quaterniond(q.w, q.x, q.y, q.z);
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(rclcpp::get_logger("godot_rviz2"), clock, 5000, "%s", ex.what());
    return std::nullopt;
  }
#endif
}

int64_t PointCloud::get_point_count()
{
  const auto last_msg = get_last_msg();
  if (!last_msg) return 0;
  return static_cast<int64_t>(CloudXyz(*last_msg.value()).size());
}

PackedVector3Array PointCloud::get_pointcloud(const String & frame_id)
{
  PackedVector3Array pointcloud;
  const auto last_msg = get_last_msg();
  if (!last_msg) return pointcloud;
  const auto & msg = *last_msg.value();

  // Transformed in double: in the map frame, the points become large coordinates, which only
  // become small again relative to the view
  const std::string frame = to_std(frame_id);
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  if (frame != msg.header.frame_id) {
    const auto found = lookup_cloud_transform(msg, frame);
    if (!found) return pointcloud;
    transform = *found;
  }

  // Convert the point cloud to a Godot array, from ROS 2 to Godot's coordinate system
  const CloudXyz cloud(msg);
  const ViewFrame view(frame);
  pointcloud.resize(static_cast<int64_t>(cloud.size()));
  Vector3 * out = pointcloud.ptrw();
  for (size_t i = 0; i < cloud.size(); ++i) {
    out[i] = view.to_godot(Eigen::Vector3d(transform * cloud.at(i)));
  }

  return pointcloud;
}

namespace
{
// Open-addressing hash set of non-zero 64-bit keys, reused across tiles (no per-key allocation)
class VoxelSet
{
public:
  void reset(size_t expected)
  {
    size_t capacity = 16;
    while (capacity < expected * 2) capacity <<= 1;
    if (slots_.size() < capacity) slots_.resize(capacity);
    mask_ = capacity - 1;
    std::fill(slots_.begin(), slots_.begin() + capacity, 0);
  }

  // Returns true if the key was not in the set yet
  bool insert(uint64_t key)
  {
    key |= 1ULL << 63;  // keep keys non-zero (0 marks an empty slot)
    size_t i = (key * 0x9E3779B97F4A7C15ULL) >> 20 & mask_;
    while (slots_[i] != 0) {
      if (slots_[i] == key) return false;
      i = (i + 1) & mask_;
    }
    slots_[i] = key;
    return true;
  }

private:
  std::vector<uint64_t> slots_;
  size_t mask_ = 0;
};

// Byte offset of a FLOAT32 field, or -1
}  // namespace

namespace
{
// Keeps one point per voxel of voxel_size [m] (ROS coordinates), in input order
class VoxelFilter
{
public:
  void reset(size_t expected, double voxel_size)
  {
    voxels_.reset(expected);
    inv_voxel_size_ = 1.0 / voxel_size;
  }

  bool keep(float x, float y, float z)
  {
    const auto ix = static_cast<uint64_t>(static_cast<int64_t>(std::floor(x * inv_voxel_size_)));
    const auto iy = static_cast<uint64_t>(static_cast<int64_t>(std::floor(y * inv_voxel_size_)));
    const auto iz = static_cast<uint64_t>(static_cast<int64_t>(std::floor(z * inv_voxel_size_)));
    return voxels_.insert(((ix & 0x1FFFFF) << 42) | ((iy & 0x1FFFFF) << 21) | (iz & 0x1FFFFF));
  }

private:
  VoxelSet voxels_;
  double inv_voxel_size_ = 1.0;
};

struct RosPoint
{
  float x, y, z;
};

// Quantizes points (Godot coordinates, relative to the tile center) to 16 bits per axis within
// the bounds of the tile
void quantize(
  const std::vector<Vector3> & points, const Vector3 & min, const Vector3 & scale,
  std::vector<uint16_t> & out)
{
  out.resize(points.size() * 3);
  const Vector3 inv(
    scale.x > 0 ? 1.0f / scale.x : 0, scale.y > 0 ? 1.0f / scale.y : 0,
    scale.z > 0 ? 1.0f / scale.z : 0);
  for (size_t i = 0; i < points.size(); ++i) {
    const Vector3 q = (points[i] - min) * inv;
    out[i * 3 + 0] = static_cast<uint16_t>(std::lround(std::clamp(q.x, 0.0f, 65535.0f)));
    out[i * 3 + 1] = static_cast<uint16_t>(std::lround(std::clamp(q.y, 0.0f, 65535.0f)));
    out[i * 3 + 2] = static_cast<uint16_t>(std::lround(std::clamp(q.z, 0.0f, 65535.0f)));
  }
}
}  // namespace

/**
 * @brief Middle of the points of msg (ROS coordinates).
 */
static Eigen::Vector3d middle_of(const CloudXyz & cloud)
{
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  size_t count = 0;
  for (size_t i = 0; i < cloud.size(); ++i) {
    const Eigen::Vector3d p = cloud.at(i);
    if (!p.allFinite()) continue;
    sum += p;
    ++count;
  }
  return Eigen::Vector3d(sum / double(std::max<size_t>(1, count)));
}

/**
 * @brief Splits msg, in frame, into tiles and downsamples each tile at every level, nearest to
 * (origin_x, origin_y) [ROS axes, relative to the view] first, passing each tile to emit.
 */
static void make_tiles(
  const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg_ptr, const std::string & frame,
  const std::vector<double> & voxel_sizes, double tile_size, double origin_x, double origin_y,
  const std::function<void(std::shared_ptr<const PointCloudTile>)> & emit)
{
  if (!msg_ptr || tile_size <= 0.0 || voxel_sizes.empty()) return;

  const auto & msg = *msg_ptr;
  const CloudXyz cloud(msg);
  const size_t num_points = cloud.size();
  if (num_points == 0) return;
  // From the message's frame to frame, if they differ; in double: in the map frame, the points
  // become large coordinates, which only become small again relative to the view
  std::optional<Eigen::Isometry3d> to_frame;
  if (frame != msg.header.frame_id) {
    to_frame = lookup_cloud_transform(msg, frame);
    if (!to_frame) return;
  }
  // (skipped when not needed: it would take about a tenth of the tiling)
  auto in_frame = [&to_frame](const Eigen::Vector3d & point) -> Eigen::Vector3d {
    return to_frame ? Eigen::Vector3d(*to_frame * point) : point;
  };
  // The points relative to the view (the tiles too)
  if (frame == kMapFrame) map_origin::resolve([&]() { return in_frame(middle_of(cloud)); });
  const ViewFrame view(frame);
  auto point_at = [&](size_t i) {
    const Eigen::Vector3d v = view.to_view(in_frame(cloud.at(i)));
    return RosPoint{float(v.x()), float(v.y()), float(v.z())};
  };

  // 1. Bucket the points by tile (counting sort of point indices)
  std::unordered_map<uint64_t, uint32_t> tile_ids;
  std::vector<std::pair<int64_t, int64_t>> tile_indices;
  std::vector<uint32_t> point_tile(num_points, UINT32_MAX);
  std::vector<uint32_t> tile_counts;
  for (size_t i = 0; i < num_points; ++i) {
    const RosPoint p = point_at(i);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    const auto tx = static_cast<int64_t>(std::floor(p.x / tile_size));
    const auto ty = static_cast<int64_t>(std::floor(p.y / tile_size));
    const uint64_t key = (static_cast<uint64_t>(tx) << 32) ^ static_cast<uint32_t>(ty);
    auto [it, inserted] = tile_ids.try_emplace(key, static_cast<uint32_t>(tile_counts.size()));
    if (inserted) {
      tile_counts.push_back(0);
      tile_indices.emplace_back(tx, ty);
    }
    point_tile[i] = it->second;
    ++tile_counts[it->second];
  }
  std::vector<size_t> tile_begin(tile_counts.size() + 1, 0);
  for (size_t t = 0; t < tile_counts.size(); ++t) tile_begin[t + 1] = tile_begin[t] + tile_counts[t];
  std::vector<uint32_t> order(tile_begin.back());
  {
    std::vector<size_t> cursor(tile_begin.begin(), tile_begin.end() - 1);
    for (size_t i = 0; i < num_points; ++i) {
      if (point_tile[i] != UINT32_MAX) order[cursor[point_tile[i]]++] = static_cast<uint32_t>(i);
    }
  }
  std::vector<uint32_t>().swap(point_tile);

  // Process the tiles nearest to the origin first (they are shown first while tiling runs)
  std::vector<uint32_t> tile_order(tile_counts.size());
  std::vector<double> tile_distance(tile_counts.size());
  for (size_t t = 0; t < tile_counts.size(); ++t) {
    tile_order[t] = static_cast<uint32_t>(t);
    const double dx = (tile_indices[t].first + 0.5) * tile_size - origin_x;
    const double dy = (tile_indices[t].second + 0.5) * tile_size - origin_y;
    tile_distance[t] = dx * dx + dy * dy;
  }
  std::sort(tile_order.begin(), tile_order.end(), [&](uint32_t a, uint32_t b) {
    return tile_distance[a] < tile_distance[b];
  });

  // 2. Per tile: downsample level by level (each level from the previous one), quantize
  VoxelFilter filter;
  std::vector<RosPoint> kept, next;
  std::vector<Vector3> relative;
  for (const uint32_t t : tile_order) {
    kept.clear();
    for (size_t k = tile_begin[t]; k < tile_begin[t + 1]; ++k) kept.push_back(point_at(order[k]));

    auto tile = std::make_shared<PointCloudTile>();
    tile->grid_x = tile_indices[t].first;
    tile->grid_y = tile_indices[t].second;
    tile->levels.resize(voxel_sizes.size());
    for (size_t level = 0; level < voxel_sizes.size(); ++level) {
      if (voxel_sizes[level] > 0.0) {
        filter.reset(kept.size(), voxel_sizes[level]);
        next.clear();
        for (const auto & p : kept) {
          if (filter.keep(p.x, p.y, p.z)) next.push_back(p);
        }
        kept.swap(next);
      }

      if (level == 0) {
        // Center and bounds from the finest level (coarser levels are subsets of it)
        double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
        for (const auto & p : kept) {
          sum_x += p.x;
          sum_y += p.y;
          sum_z += p.z;
        }
        const double n = std::max<double>(1.0, kept.size());
        tile->center = ros2_to_godot(sum_x / n, sum_y / n, sum_z / n);
      }
      relative.clear();
      for (const auto & p : kept) relative.push_back(ros2_to_godot(p.x, p.y, p.z) - tile->center);
      if (level == 0) {
        AABB bounds;
        if (!relative.empty()) bounds.position = relative[0];
        for (const auto & v : relative) bounds.expand_to(v);
        tile->min = bounds.position;
        tile->scale = bounds.size / 65535.0f;
      }
      quantize(relative, tile->min, tile->scale, tile->levels[level]);
    }
    if (tile->levels[0].empty()) continue;
    emit(tile);
  }
}

PackedVector3Array PointCloudTile::get_points(size_t level) const
{
  PackedVector3Array points;
  if (level >= levels.size()) return points;
  const auto & q = levels[level];
  points.resize(static_cast<int64_t>(q.size() / 3));
  Vector3 * dst = points.ptrw();
  for (size_t i = 0; i < q.size() / 3; ++i) {
    dst[i] = min + Vector3(q[i * 3], q[i * 3 + 1], q[i * 3 + 2]) * scale;
  }
  return points;
}

bool PointCloud::start_tiles(
  const String & frame_id, const PackedFloat64Array & voxel_sizes, double tile_size,
  const Vector3 & origin)
{
#if defined(__ANDROID__) && defined(WITH_LANELET)
  // A cloud received before the vector map must use the same origin.
  if (!map_origin::is_set()) {
    const auto node = mobile::subscription_node.lock();
    if (node && node->count_publishers("/map/vector_map") > 0) return false;
  }
#endif
  if (tiles_task_.is_running()) return false;
  const auto last_msg = get_last_msg();
  if (!last_msg) return false;
  release_last_msg();  // the worker holds the only reference: freed once tiling finished

  // New storage: tiles of the previous map are freed once their users are gone
  tiles_ = std::make_shared<TileStore>();
  tiles_taken_ = 0;
  const auto store = tiles_;
  std::vector<double> voxels(voxel_sizes.ptr(), voxel_sizes.ptr() + voxel_sizes.size());
  // Godot -> ROS axes (see ros2_to_godot()), relative to the view like the tiles
  const double origin_x = origin.x;
  const double origin_y = -origin.z;
  return tiles_task_.start(
    [last_msg, frame = to_std(frame_id), voxels, tile_size, origin_x, origin_y, store]() {
      make_tiles(
        last_msg.value(), frame, voxels, tile_size, origin_x, origin_y,
        [&store](std::shared_ptr<const PointCloudTile> tile) {
          std::lock_guard<std::mutex> lock(store->mutex);
          store->tiles.push_back(std::move(tile));
        });
      return true;
    });
}

bool PointCloud::is_tiling()
{
  if (tiles_task_.is_running()) return true;
  std::lock_guard<std::mutex> lock(tiles_->mutex);
  return tiles_taken_ < tiles_->tiles.size();
}

Array PointCloud::take_tiles()
{
  Array result;
  std::lock_guard<std::mutex> lock(tiles_->mutex);
  for (; tiles_taken_ < tiles_->tiles.size(); ++tiles_taken_) {
    const auto & tile = tiles_->tiles[tiles_taken_];
    Dictionary info;
    info["id"] = static_cast<int64_t>(tiles_taken_);
    info["center"] = tile->center;
    info["grid"] = Vector2i(static_cast<int32_t>(tile->grid_x), static_cast<int32_t>(tile->grid_y));
    PackedInt32Array counts;
    for (const auto & level : tile->levels) counts.append(static_cast<int32_t>(level.size() / 3));
    info["counts"] = counts;
    result.append(info);
  }
  return result;
}

PackedVector3Array PointCloud::get_tile_points(int64_t id, int64_t level)
{
  std::shared_ptr<const PointCloudTile> tile;
  {
    std::lock_guard<std::mutex> lock(tiles_->mutex);
    if (id < 0 || static_cast<size_t>(id) >= tiles_->tiles.size()) return PackedVector3Array();
    tile = tiles_->tiles[id];
  }
  return tile->get_points(static_cast<size_t>(level));
}
