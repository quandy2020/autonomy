/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/scene/point_cloud_occupancy.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_set>

namespace automanip {
namespace perception {
namespace {

// sensor_msgs/PointField::FLOAT32.
constexpr int kPointFieldFloat32 = 7;

struct FieldOffset {
  int offset = -1;
  int datatype = 0;
};

FieldOffset FindField(const automsgs::msgs::sensor_msgs::PointCloud2& cloud,
                      const std::string& name) {
  FieldOffset out;
  for (const auto& f : cloud.fields()) {
    if (f.name() == name) {
      out.offset = static_cast<int>(f.offset());
      out.datatype = static_cast<int>(f.datatype());
      break;
    }
  }
  return out;
}

// x/y/z must be 32-bit floats that fit within one point record.
bool IsFloat32(const FieldOffset& field, std::size_t point_step) {
  return field.offset >= 0 && field.datatype == kPointFieldFloat32 &&
         static_cast<std::size_t>(field.offset) + sizeof(float) <= point_step;
}

bool ReadFloat(const std::string& data, std::size_t idx, float* out) {
  if (!out || idx + sizeof(float) > data.size()) {
    return false;
  }
  std::memcpy(out, data.data() + idx, sizeof(float));
  return true;
}

// Integer voxel coordinate used for deduplication.
struct VoxelKey {
  int64_t x = 0;
  int64_t y = 0;
  int64_t z = 0;
  bool operator==(const VoxelKey& other) const {
    return x == other.x && y == other.y && z == other.z;
  }
};

// splitmix64 mixing keeps adjacent voxel coordinates from clustering in
// buckets, unlike the XOR of scaled coordinates used previously.
std::size_t MixHash(std::uint64_t value) {
  value += 0x9e3779b97f4a7c15ULL;
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  return static_cast<std::size_t>(value ^ (value >> 31));
}

struct VoxelKeyHash {
  std::size_t operator()(const VoxelKey& key) const {
    const std::uint64_t hx = MixHash(static_cast<std::uint64_t>(key.x));
    const std::uint64_t hy = MixHash(static_cast<std::uint64_t>(key.y));
    const std::uint64_t hz = MixHash(static_cast<std::uint64_t>(key.z));
    return static_cast<std::size_t>(
        MixHash(hx ^ (hy * 0x9e3779b97f4a7c15ULL) ^
                (hz * 0xc2b2ae3d27d4eb4fULL)));
  }
};

}  // namespace

bool OccupiedPointsFromPointCloud2(
    const automsgs::msgs::sensor_msgs::PointCloud2& cloud,
    std::vector<scene::OccupiedPoint>* points,
    const CloudToOccupancyOptions& options) {
  if (!points) {
    return false;
  }
  points->clear();
  const std::size_t point_step =
      cloud.point_step() > 0 ? cloud.point_step() : 12;
  const auto fx = FindField(cloud, "x");
  const auto fy = FindField(cloud, "y");
  const auto fz = FindField(cloud, "z");
  if (!IsFloat32(fx, point_step) || !IsFloat32(fy, point_step) ||
      !IsFloat32(fz, point_step)) {
    return false;
  }
  const std::size_t width = cloud.width();
  const std::size_t height = cloud.height();
  if (width == 0 || height == 0) {
    return false;
  }
  // Organized clouds may pad each row; fall back to packed rows when the
  // message omits row_step or reports a value smaller than one packed row.
  const std::size_t packed_row = width * point_step;
  const std::size_t row_step =
      cloud.row_step() > 0
          ? std::max<std::size_t>(cloud.row_step(), packed_row)
          : packed_row;
  const std::size_t n = width * height;
  const std::string& data = cloud.data();
  const double res =
      options.resolution > 1e-6 ? options.resolution : 0.05;
  const std::size_t reserve =
      options.max_points > 0 ? std::min(n, options.max_points) : n;
  std::unordered_set<VoxelKey, VoxelKeyHash> voxels;
  voxels.reserve(reserve);

  bool truncated = false;
  for (std::size_t row = 0; row < height && !truncated; ++row) {
    const std::size_t row_base = row * row_step;
    for (std::size_t col = 0; col < width; ++col) {
      const std::size_t base = row_base + col * point_step;
      float x = 0.f;
      float y = 0.f;
      float z = 0.f;
      if (!ReadFloat(data, base + static_cast<std::size_t>(fx.offset), &x) ||
          !ReadFloat(data, base + static_cast<std::size_t>(fy.offset), &y) ||
          !ReadFloat(data, base + static_cast<std::size_t>(fz.offset), &z)) {
        truncated = true;
        break;
      }
      if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        continue;
      }
      if (options.max_range > 0.0) {
        const double r2 = static_cast<double>(x) * x +
                          static_cast<double>(y) * y +
                          static_cast<double>(z) * z;
        if (r2 > options.max_range * options.max_range) {
          continue;
        }
      }
      const VoxelKey key{static_cast<int64_t>(std::floor(x / res)),
                         static_cast<int64_t>(std::floor(y / res)),
                         static_cast<int64_t>(std::floor(z / res))};
      if (!voxels.insert(key).second) {
        continue;
      }
      points->push_back({x, y, z});
      if (options.max_points > 0 && points->size() >= options.max_points) {
        return true;
      }
    }
  }
  return !points->empty();
}

std::size_t FilterSelfOccupiedPoints(
    const std::vector<scene::OccupiedPoint>& link_origins, double padding,
    std::vector<scene::OccupiedPoint>* points) {
  if (!points || padding <= 0.0 || link_origins.empty() || points->empty()) {
    return 0;
  }
  const double pad2 = padding * padding;
  std::size_t removed = 0;
  std::vector<scene::OccupiedPoint> kept;
  kept.reserve(points->size());
  for (const auto& p : *points) {
    bool near = false;
    for (const auto& o : link_origins) {
      const double dx = p.x - o.x;
      const double dy = p.y - o.y;
      const double dz = p.z - o.z;
      if (dx * dx + dy * dy + dz * dz <= pad2) {
        near = true;
        break;
      }
    }
    if (near) {
      ++removed;
    } else {
      kept.push_back(p);
    }
  }
  *points = std::move(kept);
  return removed;
}

}  // namespace perception
}  // namespace automanip
