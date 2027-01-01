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
 * @file spatial_index.hpp
 * @brief Bulk-loaded planar bounding boxes for polygon and edge queries.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FIELDS2COVER_UTILS_SPATIAL_INDEX_HPP_
#define AUTONOMY_PLANNING_PLANNER_FIELDS2COVER_UTILS_SPATIAL_INDEX_HPP_

#include <boost/geometry/geometries/box.hpp>
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/index/rtree.hpp>
#include <cstddef>
#include <utility>
#include <vector>

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Immutable R-tree storing object indices independently of geometry
 * lifetimes.
 *
 * Box overlap provides candidates only. Callers apply their exact predicates
 * and restore input order when operations depend on that order.
 */
class SpatialIndex {
 public:
  using Point = boost::geometry::model::d2::point_xy<double>;
  using Box = boost::geometry::model::box<Point>;
  using Entry = std::pair<Box, std::size_t>;

  /// Bulk-load boxes and their original indices without retaining the input.
  explicit SpatialIndex(const std::vector<Entry>& entries)
      : tree_(entries.begin(), entries.end()) {}

  /**
   * @brief Visits intersecting boxes, stopping when the callback returns true.
   * @return Whether a callback accepted a candidate.
   */
  template <typename Predicate>
  bool AnyIntersecting(const Box& bounds, const Predicate& accept) const {
    const auto filter = boost::geometry::index::intersects(bounds);
    for (auto it = tree_.qbegin(filter); it != tree_.qend(); ++it) {
      if (accept(it->second)) return true;
    }
    return false;
  }

  /**
   * @brief Visits boxes containing a point, including their boundaries.
   * @return True if the caller's exact test accepts a candidate.
   */
  template <typename Predicate>
  bool AnyContaining(double x, double y, const Predicate& accept) const {
    const Point point(x, y);
    return AnyIntersecting(Box(point, point), accept);
  }

 private:
  boost::geometry::index::rtree<Entry, boost::geometry::index::quadratic<16>>
      tree_;
};

}  // namespace autonomy::planning::planner::fields2cover

#endif  // AUTONOMY_PLANNING_PLANNER_FIELDS2COVER_UTILS_SPATIAL_INDEX_HPP_
