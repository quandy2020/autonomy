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
 * @file work_spatial_index.hpp
 * @brief Candidate work segments near live path obstruction reports.
 */
#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_SPATIAL_INDEX_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_SPATIAL_INDEX_HPP_

#include <algorithm>
#include <cstddef>
#include <vector>

#include "autonomy/planning/planner/fields2cover/utils/spatial_index.hpp"
#include "autonomy/task/navigation/coverage/segment.hpp"
#include "autonomy/task/navigation/coverage/work_obstruction.hpp"

namespace autonomy::task::coverage {

/**
 * @brief Index work envelopes by original route position, independent of tour
 * order. Trimming an endpoint leaves a conservative envelope. Rebuild on route
 * replacement.
 */
class WorkSpatialIndex {
 public:
  explicit WorkSpatialIndex(const std::vector<Segment>& segments)
      : index_(Entries(segments)), marked_(segments.size()) {}

  /**
   * @brief Select the next contiguous work chunk for a fresh costmap query.
   * A transfer, reverse pass, or final chunk cannot be grouped for deferral.
   * Candidates must be sorted as returned by Query().
   */
  static bool CanProbeNext(const std::vector<Segment>& segments,
                           std::size_t current,
                           const std::vector<std::size_t>& candidates) {
    if (current >= segments.size() || segments.size() - current < 3)
      return false;
    const auto& next = segments[current + 1];
    return next.work && !next.transit && !next.backward &&
           next.path.poses_size() >= 2 &&
           segments[current + 2].path.poses_size() > 0 &&
           std::binary_search(candidates.begin(), candidates.end(),
                              current + 1);
  }

  /// A later hit leaves a potentially useful prefix. Preserve its normal check.
  static bool EntryBlocked(const WorkObstruction::Reply& reply, int poses) {
    return WorkObstruction::IsConsistent(reply, poses) && !reply.is_valid() &&
           reply.invalid_pose_indices(0) == 0;
  }

  /**
   * @brief Collect work chunks near each contiguous run of blocked samples.
   * @param[in] path Unsent path checked by the planner.
   * @param[in] reply Consistent full-path validation response.
   * @param[in] clearance Candidate search margin in metres.
   * @param[out] matches Sorted zero-based candidate indices in the original
   * route. Overlap is advisory and does not establish collision or clearance.
   */
  void Query(const NavPath& path, const WorkObstruction::Reply& reply,
             double clearance, std::vector<std::size_t>& matches) {
    matches.clear();
    const int count = reply.invalid_pose_indices_size();
    for (int i = 0; i < count;) {
      const int first = reply.invalid_pose_indices(i++);
      int last = first;
      while (i < count && reply.invalid_pose_indices(i) == last + 1) {
        last = reply.invalid_pose_indices(i++);
      }
      index_.AnyIntersecting(Bounds(path, first, last, clearance),
                             [&](std::size_t id) {
                               if (!marked_[id]) {
                                 matches.push_back(id);
                                 marked_[id] = true;
                               }
                               return false;
                             });
    }
    std::sort(matches.begin(), matches.end());
    for (const auto id : matches) marked_[id] = false;
  }

 private:
  using Index = f2c::SpatialIndex;
  static Index::Box Bounds(const NavPath& path, int first, int last,
                           double margin) {
    const auto& start = path.poses(first).pose().position();
    double left = start.x(), right = start.x();
    double bottom = start.y(), top = start.y();
    for (int i = first + 1; i <= last; ++i) {
      const auto& point = path.poses(i).pose().position();
      left = std::min(left, point.x());
      right = std::max(right, point.x());
      bottom = std::min(bottom, point.y());
      top = std::max(top, point.y());
    }
    return Index::Box(Index::Point(left - margin, bottom - margin),
                      Index::Point(right + margin, top + margin));
  }

  static std::vector<Index::Entry> Entries(
      const std::vector<Segment>& segments) {
    std::vector<Index::Entry> entries;
    for (std::size_t i = 0; i < segments.size(); ++i) {
      const auto& segment = segments[i];
      const auto& path = segment.path;
      if (segment.work && !segment.transit && path.poses_size() > 0) {
        entries.emplace_back(Bounds(path, 0, path.poses_size() - 1, 0.0), i);
      }
    }
    return entries;
  }

  Index index_;
  std::vector<unsigned char> marked_;
};

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_SPATIAL_INDEX_HPP_
