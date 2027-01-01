/* Copyright 2026 Autodriver contributors. Licensed under Apache-2.0. */
#pragma once
/**
 * @file free_space.hpp
 * @brief Prepare polygon boundaries for repeated collision checks.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <utility>
#include <vector>

#include "autonomy/planning/planner/fields2cover/types.hpp"
#include "autonomy/planning/planner/fields2cover/utils/spatial_index.hpp"

namespace autonomy::planning::planner::fields2cover::pp::detail {

// Prepared ring coordinates keep collision checking independent of repeatedly
// allocating native geometry objects for every steering sample.

/**
 * @class FreeSpace
 * @brief Polygon free space used by the steering search and link checks.
 *
 * Ring bounds reject distant polygons. Long rings use a packed R-tree
 * over edge envelopes. Short rings scan cached coordinates directly.
 * Both paths use the same exact boundary and segment predicates.
 */
class FreeSpace {
 public:
  /**
   * @brief Flattens the cells into cached ring coordinates.
   * @param[in] cells Free-space polygons; holes follow their outer ring.
   */
  explicit FreeSpace(const F2CCells& cells) {
    Init(cells);
  }

  /**
   * @brief Builds a C-space free region shrunk by @p clearance [m] so
   *        centerline collision tests enforce circular robot footprint safety.
   */
  static FreeSpace WithClearance(const F2CCells& cells, double clearance) {
    if (clearance > 0.0) {
      return FreeSpace(cells.buffer(-clearance));
    }
    return FreeSpace(cells);
  }

  double min_x{0.0}, min_y{0.0}, max_x{0.0}, max_y{0.0};

  /**
   * @brief Point-in-free-space test.
   * @param[in] p Query point in map coordinates.
   * @return True when @p p is inside a cell and outside every hole.
   */
  bool Contains(const F2CPoint& p) const {
    return Contains(p.GetX(), p.GetY());
  }

  /**
   * @brief Point-in-free-space test on raw coordinates.
   * @param[in] x Query abscissa in map coordinates.
   * @param[in] y Query ordinate in map coordinates.
   * @return True when the point is inside a cell and outside every hole.
   */
  bool Contains(double x, double y) const {
    if (!std::isfinite(x) || !std::isfinite(y)) return false;
    if (x < min_x - 1e-8 || x > max_x + 1e-8 || y < min_y - 1e-8 ||
        y > max_y + 1e-8) {
      return false;
    }
    for (const auto& rings : cells_) {
      if (!InsideRing(rings.front(), x, y)) {
        continue;
      }
      bool hole = false;
      for (size_t i = 1; i < rings.size(); ++i) {
        if (InsideRing(rings[i], x, y)) {
          hole = true;
          break;
        }
      }
      if (!hole) {
        return true;
      }
    }
    return false;
  }

  /**
   * @brief Straight-line test used by the steering validator.
   * @param[in] a Segment start point.
   * @param[in] b Segment end point.
   * @return True when the open segment stays inside the free space.
   */
  bool Segment(const F2CPoint& a, const F2CPoint& b) const {
    const double ax = a.GetX();
    const double ay = a.GetY();
    const double bx = b.GetX();
    const double by = b.GetY();
    if (!Contains(ax, ay) || !Contains(bx, by) ||
        !Contains((ax + bx) * 0.5, (ay + by) * 0.5)) {
      return false;
    }
    const double seg_min_x = std::min(ax, bx) - 1e-8;
    const double seg_max_x = std::max(ax, bx) + 1e-8;
    const double seg_min_y = std::min(ay, by) - 1e-8;
    const double seg_max_y = std::max(ay, by) + 1e-8;
    // End points can lie inside while a long straight cuts a concave boundary
    // or a small hole. Check every boundary edge as well as the midpoint.
    for (const auto& rings : cells_)
      for (const auto& ring : rings) {
        if (ring.points.size() < 2) {
          continue;
        }
        const Box& box = ring.box;
        if (seg_max_x < box.min_x || seg_min_x > box.max_x ||
            seg_max_y < box.min_y || seg_min_y > box.max_y) {
          continue;
        }
        const Box query{seg_min_x, seg_min_y, seg_max_x, seg_max_y};
        if (ring.AnyEdge(query, [&](const auto& from, const auto& to) {
              const double a1 = Cross(ax, ay, bx, by, from[0], from[1]);
              const double a2 = Cross(ax, ay, bx, by, to[0], to[1]);
              const double b1 = Cross(from[0], from[1], to[0], to[1], ax, ay);
              const double b2 = Cross(from[0], from[1], to[0], to[1], bx, by);
              return ((a1 > 1e-9 && a2 < -1e-9) || (a1 < -1e-9 && a2 > 1e-9)) &&
                     ((b1 > 1e-9 && b2 < -1e-9) || (b1 < -1e-9 && b2 > 1e-9));
            })) {
          return false;
        }
      }
    return true;
  }

 private:
  void Init(const F2CCells& cells) {
    for (const auto& cell : cells) {
      std::vector<Ring> rings;
      for (const auto& ring : cell) {
        Ring cached;
        cached.points.reserve(ring.size());
        for (size_t i = 0; i < ring.size(); ++i) {
          const auto point = ring[i];
          cached.points.push_back({point.GetX(), point.GetY()});
        }
        if (cached.points.size() <= 2) {
          continue;
        }
        cached.box = BoxOf(cached.points);
        cached.BuildIndex();
        rings.push_back(std::move(cached));
      }
      if (!rings.empty()) {
        cells_.push_back(std::move(rings));
      }
    }
    min_x = cells.GetDimMinX();
    min_y = cells.GetDimMinY();
    max_x = cells.GetDimMaxX();
    max_y = cells.GetDimMaxY();
  }

  struct Box {
    double min_x, min_y, max_x, max_y;
  };
  struct Ring {
    std::vector<std::array<double, 2>> points;
    Box box{0.0, 0.0, 0.0, 0.0};
    using Point = SpatialIndex::Point;
    using Envelope = SpatialIndex::Box;
    std::shared_ptr<const SpatialIndex> index;

    /// Store end-vertex indices, never pointers into movable coordinate arrays.
    void BuildIndex() {
      constexpr size_t kMinIndexedPoints = 64;
      if (points.size() < kMinIndexedPoints) return;
      std::vector<SpatialIndex::Entry> edges;
      edges.reserve(points.size());
      for (size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
        const auto& a = points[j];
        const auto& b = points[i];
        const Point low(std::min(a[0], b[0]), std::min(a[1], b[1]));
        const Point high(std::max(a[0], b[0]), std::max(a[1], b[1]));
        edges.emplace_back(Envelope(low, high), i);
      }
      index = std::make_shared<SpatialIndex>(edges);
    }

    /// Visit candidate edges until the exact predicate reports a hit.
    template <typename Predicate>
    bool AnyEdge(const Box& query, const Predicate& hit) const {
      if (!index) {
        for (size_t i = 0, j = points.size() - 1; i < points.size(); j = i++) {
          if (hit(points[j], points[i])) return true;
        }
        return false;
      }
      const Envelope bounds(Point(query.min_x, query.min_y),
                            Point(query.max_x, query.max_y));
      return index->AnyIntersecting(bounds, [&](size_t i) {
        return hit(points[i == 0 ? points.size() - 1 : i - 1], points[i]);
      });
    }
  };

  static Box BoxOf(const std::vector<std::array<double, 2>>& points) {
    Box box{points.front()[0], points.front()[1], points.front()[0],
            points.front()[1]};
    for (const auto& point : points) {
      box.min_x = std::min(box.min_x, point[0]);
      box.min_y = std::min(box.min_y, point[1]);
      box.max_x = std::max(box.max_x, point[0]);
      box.max_y = std::max(box.max_y, point[1]);
    }
    return box;
  }

  static double Cross(double ax, double ay, double bx, double by, double px,
                      double py) {
    return (bx - ax) * (py - ay) - (by - ay) * (px - ax);
  }

  /**
   * @brief Even-odd point in ring test with a bounding box prefilter.
   * @param[in] ring Cached ring coordinates and its bounding box.
   * @param[in] x Query abscissa.
   * @param[in] y Query ordinate.
   * @return True when the point lies inside or on the ring boundary.
   */
  static bool InsideRing(const Ring& ring, double x, double y) {
    const Box& box = ring.box;
    if (x < box.min_x - 1e-8 || x > box.max_x + 1e-8 || y < box.min_y - 1e-8 ||
        y > box.max_y + 1e-8) {
      return false;
    }
    bool inside = false;
    // Include the boundary tolerance on both sides of the horizontal ray.
    const Box ray{x - 1e-8, y - 1e-8, box.max_x + 1e-8, y + 1e-8};
    const bool boundary = ring.AnyEdge(ray, [&](const auto& a, const auto& b) {
      const double ax = a[0];
      const double ay = a[1];
      const double bx = b[0];
      const double by = b[1];
      if (std::fabs(Cross(ax, ay, bx, by, x, y)) < 1e-8 &&
          x >= std::min(ax, bx) - 1e-8 && x <= std::max(ax, bx) + 1e-8 &&
          y >= std::min(ay, by) - 1e-8 && y <= std::max(ay, by) + 1e-8) {
        return true;
      }
      if ((ay > y) != (by > y) &&
          x < (bx - ax) * (y - ay) / (by - ay) + ax) {
        inside = !inside;
      }
      return false;
    });
    return boundary || inside;
  }

  std::vector<std::vector<Ring>> cells_;
};

}  // namespace autonomy::planning::planner::fields2cover::pp::detail
