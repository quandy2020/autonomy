/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file path_validation.hpp
 * @brief Strict centerline collision checks on a locked costmap.
 */
#ifndef AUTONOMY_PLANNING_COMMON_PATH_VALIDATION_HPP_
#define AUTONOMY_PLANNING_COMMON_PATH_VALIDATION_HPP_

#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/srvs/is_path_valid.pb.h>

#include <cmath>
#include <limits>
#include <utility>

#include "autonomy/common/math/grid_traversal.hpp"
#include "autonomy/map/costmap_2d/costmap_2d.hpp"

namespace autonomy::planning::common {

/**
 * @brief Checks a path suffix against one costmap snapshot.
 * @param[in] path Poses in the costmap frame.
 * @param[in] first First pose to check, zero for a full unsent path.
 * @param[in] collect_all Collect both endpoints of every blocked segment.
 * @param[in] grid Costmap held under the caller's lock.
 * @param[in] cell_free Predicate implementing cost and unknown-cell policy.
 * @param[out] reply Ordered, unique blocked indices in the original path.
 * @return True only for a nonempty traversable suffix.
 */
template <typename CellFree>
bool ValidateGridPath(const automsgs::msgs::nav_msgs::Path& path, int first,
                      bool collect_all, const map::costmap_2d::Costmap2D& grid,
                      const CellFree& cell_free,
                      automsgs::srvs::IsPathValid_Response& reply) {
  reply.clear_invalid_pose_indices();
  reply.set_strict_validation_performed(false);
  const double resolution = grid.getResolution();
  const double origin_x = grid.getOriginX();
  const double origin_y = grid.getOriginY();
  const auto width = grid.getSizeInCellsX();
  const auto height = grid.getSizeInCellsY();
  if (first < 0 || first >= path.poses_size() || !std::isfinite(resolution) ||
      resolution <= 0.0 || !std::isfinite(origin_x) ||
      !std::isfinite(origin_y) || width == 0 || height == 0 ||
      width > std::numeric_limits<int>::max() ||
      height > std::numeric_limits<int>::max())
    return false;

  reply.set_strict_validation_performed(true);
  int last_blocked = -1;
  std::pair<double, double> previous;
  for (int i = first; i < path.poses_size(); ++i) {
    const auto& point = path.poses(i).pose().position();
    const std::pair<double, double> current{
        (point.x() - origin_x) / resolution,
        (point.y() - origin_y) / resolution};
    const bool clear = ::autonomy::common::math::GridSegmentFree(
        i == first ? current : previous, current, static_cast<int>(width),
        static_cast<int>(height), cell_free);
    previous = current;
    if (clear) continue;
    // A hit between free samples has no pose of its own. Exclude the
    // entire bracket when deriving a prefix or suffix for a bypass.
    if (collect_all && i > first && last_blocked < i - 1) {
      reply.add_invalid_pose_indices(i - 1);
    }
    reply.add_invalid_pose_indices(i);
    last_blocked = i;
    if (!collect_all) return false;
  }
  return last_blocked < 0;
}

}  // namespace autonomy::planning::common

#endif  // AUTONOMY_PLANNING_COMMON_PATH_VALIDATION_HPP_
