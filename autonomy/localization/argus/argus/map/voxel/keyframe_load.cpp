/*
 * Copyright 2026 The Openbot Authors
 */
#include "map/voxel/keyframe_load.hpp"

#include "frontend/lidar/odometry/point_var.hpp"

namespace argus {
namespace vxslam {

bool KeyframeLoading(std::unordered_map<VoxelKey, SlidingOctree*>* feat_map,
                     const std::vector<Keyframe*>& keyframes,
                     const Eigen::Vector3d& curr_p, double radius_m,
                     int win_size, int* history_kfsize, double jour) {
  if (feat_map == nullptr || history_kfsize == nullptr ||
      *history_kfsize <= 0 || keyframes.empty() || win_size <= 0) {
    return false;
  }
  const double r2 = radius_m * radius_m;
  Keyframe* nearest = nullptr;
  double best = r2;
  for (Keyframe* kf : keyframes) {
    if (kf == nullptr || !kf->exist || kf->plptr == nullptr) {
      continue;
    }
    const double d2 = (kf->x0.p - curr_p).squaredNorm();
    if (d2 > best) {
      continue;
    }
    best = d2;
    nearest = kf;
  }
  if (nearest == nullptr) {
    return false;
  }
  PointVarList pvec;
  pvec.reserve(nearest->plptr->size());
  PointVar pv;
  pv.var.setZero();
  for (const PointType& ap : nearest->plptr->points) {
    pv.pnt << ap.x, ap.y, ap.z;
    pv.pnt = nearest->x0.R * pv.pnt + nearest->x0.p;
    pvec.push_back(pv);
  }
  CutVoxel(*feat_map, pvec, win_size, jour);
  nearest->exist = 0;
  --(*history_kfsize);
  return true;
}

}  // namespace vxslam
}  // namespace argus
