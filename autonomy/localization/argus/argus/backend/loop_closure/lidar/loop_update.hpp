/*
 * Copyright 2026 The Openbot Authors
 */
#ifndef ARGUS_VXSLAM_LOOP_UPDATE_HPP_
#define ARGUS_VXSLAM_LOOP_UPDATE_HPP_

#include <unordered_map>
#include <vector>

#include "frontend/lidar/imu/imu_state.hpp"
#include "frontend/lidar/odometry/point_var.hpp"
#include "map/voxel/sliding_octree.hpp"
#include "map/voxel/voxel_key_hash.hpp"

namespace argus {
namespace vxslam {

/**
 * @brief Rebuild the sliding window map (Voxel-SLAM loop_update window cut).
 *
 * Clears @p feat_map, inserts window scans, Recuts the whole table once.
 * @p feat_slide receives the window voxels (same pointers as @p feat_map).
 */
void LoopUpdateMap(std::unordered_map<VoxelKey, SlidingOctree*>* feat_map,
                   const std::vector<ImuState>& x_buf,
                   const std::vector<PointVarListPtr>& pvec_buf, int win_count,
                   int win_size, std::vector<FrameWindow*>* sw_pool,
                   std::unordered_map<VoxelKey, SlidingOctree*>* feat_slide =
                       nullptr);

}  // namespace vxslam
}  // namespace argus

#endif
