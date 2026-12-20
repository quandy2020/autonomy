/*
 * Copyright 2026 The Openbot Authors
 *
 * Signed Euclidean distance field from PlanningScene geometry.
 */

#include "automanip/planner/chomp/voxel_distance_field.hpp"

#include <algorithm>
#include <cmath>

#include <automsgs/msgs/shape_msgs/solid_primitive.pb.h>


namespace automanip {
namespace planner {
using SP = automsgs::msgs::shape_msgs::SolidPrimitive;

void VoxelDistanceField::WorldToIndex(double x, double y, double z, int* ix,
                                      int* iy, int* iz) const {
  *ix = static_cast<int>(std::floor((x - ox_) / resolution_));
  *iy = static_cast<int>(std::floor((y - oy_) / resolution_));
  *iz = static_cast<int>(std::floor((z - oz_) / resolution_));
}

void VoxelDistanceField::RasterizeSphere(double cx, double cy, double cz,
                                         double r) {
  const int ir = static_cast<int>(std::ceil(r / resolution_)) + 1;
  int cx_i, cy_i, cz_i;
  WorldToIndex(cx, cy, cz, &cx_i, &cy_i, &cz_i);
  for (int iz = cz_i - ir; iz <= cz_i + ir; ++iz) {
    for (int iy = cy_i - ir; iy <= cy_i + ir; ++iy) {
      for (int ix = cx_i - ir; ix <= cx_i + ir; ++ix) {
        if (!InBounds(ix, iy, iz)) {
          continue;
        }
        const double x = ox_ + (ix + 0.5) * resolution_;
        const double y = oy_ + (iy + 0.5) * resolution_;
        const double z = oz_ + (iz + 0.5) * resolution_;
        const double d = std::sqrt((x - cx) * (x - cx) + (y - cy) * (y - cy) +
                                   (z - cz) * (z - cz));
        if (d <= r || (ix == cx_i && iy == cy_i && iz == cz_i)) {
          data_[static_cast<std::size_t>(Index(ix, iy, iz))] = 0.0f;
        }
      }
    }
  }
}

void VoxelDistanceField::EuclideanTransform() {
  // A squared Euclidean transform is separable. On each line build the
  // lower envelope of parabolas f(site) + (x - site)^2 in linear time.
  const int n = std::max({nx_, ny_, nz_});
  std::vector<int> sites(n);
  std::vector<double> starts(n), values(n);
  std::vector<float> squared(data_.size());
  const auto line = [&](int offset, int stride, int length) {
    int last = 0;
    sites[0] = 0;
    starts[0] = -std::numeric_limits<double>::infinity();
    values[0] = squared[offset];
    for (int x = 1; x < length; ++x) {
      values[x] = squared[offset + x * stride];
      double cross;
      for (;;) {
        const int site = sites[last];
        cross = 0.5 * (x + site + (values[x] - values[site]) / (x - site));
        if (last == 0 || cross > starts[last]) break;
        --last;
      }
      sites[++last] = x;
      starts[last] = cross;
    }
    int active = 0;
    for (int x = 0; x < length; ++x) {
      while (active < last && starts[active + 1] <= x) ++active;
      const int site = sites[active];
      const int delta = x - site;
      squared[offset + x * stride] = values[site] + delta * delta;
    }
  };
  const float far = 3 * n * n + 1;
  const auto transform = [&](bool inside) {
    for (std::size_t i = 0; i < data_.size(); ++i)
      squared[i] = ((data_[i] <= 0) == inside) ? far : 0;
    for (int z = 0; z < nz_; ++z)
      for (int y = 0; y < ny_; ++y) line(Index(0, y, z), 1, nx_);
    for (int z = 0; z < nz_; ++z)
      for (int x = 0; x < nx_; ++x) line(Index(x, 0, z), nx_, ny_);
    for (int y = 0; y < ny_; ++y)
      for (int x = 0; x < nx_; ++x) line(Index(x, y, 0), nx_ * ny_, nz_);
    for (std::size_t i = 0; i < data_.size(); ++i) {
      if ((data_[i] <= 0) != inside) continue;
      const double d =
          squared[i] >= far
              ? max_distance_
              : std::min(max_distance_,
                         resolution_ * (std::sqrt(squared[i]) - 0.5));
      data_[i] = inside ? -d : d;
    }
  };
  transform(false);
  transform(true);
}

void VoxelDistanceField::Build(const scene::PlanningScene* scene,
                               double resolution, double padding,
                               double max_distance) {
  shapes_.clear();
  data_.clear();
  nx_ = ny_ = nz_ = 0;
  resolution_ = std::max(1e-3, resolution);
  max_distance_ = std::max(resolution_, max_distance);
  if (!scene) {
    return;
  }

  for (const auto& object : scene->GetCollisionObjects()) {
    const auto add = [&](int type, const auto& pose,
                         const Eigen::Vector3d& half,
                         const Eigen::Vector3d& offset) {
      const auto& p = pose.position();
      const auto& q = pose.orientation();
      Eigen::Quaterniond rotation(q.w(), q.x(), q.y(), q.z());
      if (rotation.squaredNorm() < 1e-24) rotation.setIdentity();
      rotation.normalize();
      shapes_.push_back(
          {object.id(), type, rotation.conjugate().toRotationMatrix(),
           Eigen::Vector3d(p.x(), p.y(), p.z()) + rotation * offset, half});
    };
    for (int i = 0; i < object.primitives_size(); ++i) {
      const auto& primitive = object.primitives(i);
      const auto& dims = primitive.dimensions();
      Eigen::Vector3d half;
      if (primitive.type() == SP::SPHERE && dims.size() >= 1)
        half.setConstant(dims.Get(0));
      else if (primitive.type() == SP::CYLINDER && dims.size() >= 2)
        half << dims.Get(1), dims.Get(1), dims.Get(0) / 2;
      else if (primitive.type() == SP::BOX && dims.size() >= 3)
        half << dims.Get(0) / 2, dims.Get(1) / 2, dims.Get(2) / 2;
      else
        continue;
      add(primitive.type(),
          i < object.primitive_poses_size() ? object.primitive_poses(i)
                                            : object.pose(),
          half, Eigen::Vector3d::Zero());
    }
    for (int i = 0; i < object.meshes_size(); ++i) {
      Eigen::AlignedBox3d bounds;
      for (const auto& v : object.meshes(i).vertices())
        bounds.extend(Eigen::Vector3d(v.x(), v.y(), v.z()));
      if (!bounds.isEmpty())
        add(SP::BOX,
            i < object.mesh_poses_size() ? object.mesh_poses(i) : object.pose(),
            bounds.sizes() / 2, bounds.center());
    }
  }
  const auto occ = scene->OccupiedPoints();
  if (occ.empty()) return;

  double xmin = 1e9, ymin = 1e9, zmin = 1e9;
  double xmax = -1e9, ymax = -1e9, zmax = -1e9;
  auto expand = [&](double x, double y, double z, double r) {
    xmin = std::min(xmin, x - r);
    ymin = std::min(ymin, y - r);
    zmin = std::min(zmin, z - r);
    xmax = std::max(xmax, x + r);
    ymax = std::max(ymax, y + r);
    zmax = std::max(zmax, z + r);
  };
  const double ores = std::max(1e-3, scene->OccupancyResolution());
  for (const auto& p : occ) {
    expand(p.x, p.y, p.z, ores + padding);
  }
  if (xmax < xmin) {
    return;
  }

  constexpr int kMaxDim = 158;  // Reserve two cells for origin alignment.
  resolution_ = std::max({resolution_, (xmax - xmin) / kMaxDim,
                          (ymax - ymin) / kMaxDim, (zmax - zmin) / kMaxDim});
  // Center the first occupied sample on a grid point so sub-voxel obstacles
  // survive interpolation even when the occupancy resolution is much finer.
  const auto origin = [&](double minimum, double anchor) {
    return anchor -
           (std::ceil((anchor - minimum) / resolution_) + 0.5) * resolution_;
  };
  ox_ = origin(xmin, occ.front().x);
  oy_ = origin(ymin, occ.front().y);
  oz_ = origin(zmin, occ.front().z);
  nx_ = std::max(1, static_cast<int>(std::ceil((xmax - ox_) / resolution_)));
  ny_ = std::max(1, static_cast<int>(std::ceil((ymax - oy_) / resolution_)));
  nz_ = std::max(1, static_cast<int>(std::ceil((zmax - oz_) / resolution_)));
  data_.assign(static_cast<std::size_t>(nx_ * ny_ * nz_), 1.0f);
  for (const auto& p : occ) {
    RasterizeSphere(p.x, p.y, p.z, 0.5 * ores);
  }
  EuclideanTransform();
}

double VoxelDistanceField::Distance(double x, double y, double z,
                                    const scene::PlanningScene* scene,
                                    const std::string& link) const {
  double distance = max_distance_;
  const Eigen::Vector3d point(x, y, z);
  for (const auto& shape : shapes_) {
    if (scene && !link.empty() && scene->IsCollisionAllowed(link, shape.id))
      continue;
    const Eigen::Vector3d local = shape.inverse * (point - shape.center);
    double d;
    if (shape.type == SP::SPHERE) {
      d = local.norm() - shape.half.x();
    } else if (shape.type == SP::CYLINDER) {
      const Eigen::Vector2d q(local.head<2>().norm() - shape.half.x(),
                              std::abs(local.z()) - shape.half.z());
      d = q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
    } else {
      const Eigen::Vector3d q = local.cwiseAbs() - shape.half;
      d = q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
    }
    distance = std::min(distance, d);
  }
  if (data_.empty()) return distance;
  // Cell samples live at voxel centers. Interpolate all eight neighbors.
  const Eigen::Vector3d grid =
      (point - Eigen::Vector3d(ox_, oy_, oz_)) / resolution_ -
      Eigen::Vector3d::Constant(0.5);
  if (!grid.allFinite() || grid.minCoeff() < -1 || grid.x() >= nx_ ||
      grid.y() >= ny_ || grid.z() >= nz_)
    return distance;
  const Eigen::Vector3i base = grid.array().floor().cast<int>();
  const Eigen::Vector3d fraction = grid - base.cast<double>();
  double sampled = 0;
  for (int mask = 0; mask < 8; ++mask) {
    Eigen::Vector3i index = base;
    double weight = 1;
    for (int k = 0; k < 3; ++k) {
      const bool upper = mask & (1 << k);
      index[k] += upper;
      weight *= upper ? fraction[k] : 1 - fraction[k];
    }
    sampled += weight * (InBounds(index.x(), index.y(), index.z())
                             ? data_[Index(index.x(), index.y(), index.z())]
                             : max_distance_);
  }
  return std::min(distance, sampled);
}

void VoxelDistanceField::Gradient(double x, double y, double z, double* gx,
                                  double* gy, double* gz,
                                  const scene::PlanningScene* scene,
                                  const std::string& link) const {
  const double h = std::min(1e-3, resolution_ * 0.5);
  const auto d = [&](double a, double b, double c) {
    return Distance(a, b, c, scene, link);
  };
  *gx = (d(x + h, y, z) - d(x - h, y, z)) / (2 * h);
  *gy = (d(x, y + h, z) - d(x, y - h, z)) / (2 * h);
  *gz = (d(x, y, z + h) - d(x, y, z - h)) / (2 * h);
}

}  // namespace planner
}  // namespace automanip
