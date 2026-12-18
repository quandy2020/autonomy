/*
 * Copyright 2026 The Openbot Authors
 */
#include "backend/loop_closure/lidar/loop_update.hpp"

#include "frontend/lidar/odometry/point_cov.hpp"
#include "glog/logging.h"

namespace argus {
namespace vxslam {

void LoopUpdateMap(std::unordered_map<VoxelKey, SlidingOctree*>* feat_map,
                   const std::vector<ImuState>& x_buf,
                   const std::vector<PointVarListPtr>& pvec_buf, int win_count,
                   int win_size, std::vector<FrameWindow*>* sw_pool,
                   std::unordered_map<VoxelKey, SlidingOctree*>* feat_slide) {
  if (feat_map == nullptr || sw_pool == nullptr) {
    return;
  }
  LOG(INFO) << "LoopUpdateMap win_count=" << win_count
            << " pool=" << sw_pool->size();

  for (auto& kv : *feat_map) {
    kv.second->clear_slwd(*sw_pool);
    delete kv.second;
  }
  feat_map->clear();
  if (feat_slide != nullptr) {
    feat_slide->clear();
  }

  std::unordered_map<VoxelKey, SlidingOctree*> slide;
  const int n = std::min(win_count, static_cast<int>(pvec_buf.size()));
  for (int i = 0; i < n; ++i) {
    if (!pvec_buf[static_cast<size_t>(i)]) {
      continue;
    }
    VectorList<3> pwld;
    PointVarList tmp = *pvec_buf[static_cast<size_t>(i)];
    UpdateWorldVars(x_buf[static_cast<size_t>(i)], &tmp, &pwld);
    auto ptr = std::make_shared<PointVarList>(std::move(tmp));
    CutVoxel(*feat_map, ptr, i, slide, win_size, pwld, *sw_pool);
  }
  std::vector<ImuState> xs = x_buf;
  for (auto& kv : *feat_map) {
    if (kv.second != nullptr) {
      kv.second->Recut(win_count, xs, *sw_pool);
    }
  }
  if (feat_slide != nullptr) {
    *feat_slide = std::move(slide);
  }
}

}  // namespace vxslam
}  // namespace argus
