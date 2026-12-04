/* Copyright 2026 The Openbot Authors. */
/**
 * @file contour_polygon.hpp
 * @brief Closed obstacle polygons and FAR-style free-space connectivity checks.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "autonomy/planning/planner/vista/obstacle_contour.hpp"
#include "autonomy/planning/planner/vista/visibility_graph.hpp"

namespace autonomy::planning::planner::vista {

/** @brief Closed obstacle polygons extracted from one snapshot. */
struct ContourMap {
    std::vector<ContourPolygon> polygons;  ///< Closed boundaries in the map frame.
};

/**
 * @brief Trace 4-connected occupied components into simplified closed polygons.
 * @details FAR Planner derives contours from an image; Vista derives the same
 *          ordered boundaries deterministically from the costmap lattice.
 */
class ContourPolygonExtractor {
public:
    /** @brief Extract polygons intersecting the clipped update regions and all matching contour vertices. */
    ContourMap Extract(const perception::MapReadView& view,
                       const std::vector<Bounds2d>& regions,
                       const EdgeValidator& validator,
                       const std::optional<Pose2d>& robot = std::nullopt,
                       double simplify_epsilon = -1.0,
                       int dilation_cells = 0,
                       bool add_window_boundary = true) const;
};

/** @brief Even-odd point-in-polygon test for a closed contour. */
bool PointInPolygon(const std::vector<Pose2d>& polygon, const Pose2d& point);

/** @brief Strict segment/polygon intersection, including collinear overlap. */
bool SegmentIntersectsPolygon(const Pose2d& from, const Pose2d& to,
                              const std::vector<Pose2d>& polygon);

/**
 * @brief Check a chord against closed obstacle boundaries and the costmap lattice.
 * @param allow_unknown Admit unmapped cells; occupied cells always reject.
 */
bool SegmentClearOfPolygons(const Pose2d& from, const Pose2d& to,
                            const std::map<std::uint64_t, ContourPolygon>& polygons,
                            const autonomy::navigation::GridMap& map,
                            bool allow_unknown, bool check_lattice = true);

}  // namespace autonomy::planning::planner::vista
