/* Copyright 2026 The Openbot Authors. */
/** @file edge_validator.hpp
 * @brief Snapshot-bound route geometry checks with one robot footprint inflation.
 */
#pragma once
#include "autonomy/planning/planner/vista/visibility_graph.hpp"
#include "autonomy/common/navigation/safety.hpp"

namespace autonomy::planning::planner::vista {
/** @brief Validate poses and chords against one immutable route-model snapshot. */
class EdgeValidator {
public:
    /**
     * @brief Build geometry checks, compensating for already inflated grids.
     * @param check_lattice False disables the costmap occupancy sweep, matching
     *        FAR's polygon-only graph admission (the command gate still owns
     *        execution safety).
     */
    EdgeValidator(const perception::MapReadView& map, autonomy::navigation::SafetyOptions options,
                  bool check_lattice = true);
    /** @brief Check pose footprint and available height evidence. */
    bool PoseSafe(const Pose2d& pose) const;
    /** @brief Allow only a bounded near-field deficit for a route start escape. */
    bool StartEscapable(const Pose2d& pose) const;
    /**
     * @brief Certify both chord directions and record source revision and bounds.
     * @param project_distance FAR ReprojectEdge trim, metres; 0 checks the full chord.
     */
    VisibilityEdge Validate(NodeId a, const Pose2d& from, NodeId b, const Pose2d& to,
                            double project_distance = 0.0) const;
    /** @brief Admit a chord without the occupancy sweep (contour-chain edges). */
    VisibilityEdge PolygonOnly(NodeId a, const Pose2d& from, NodeId b, const Pose2d& to) const;
    /** @brief Expose the same geometry model to independent grid routing. */
    const autonomy::navigation::GeometrySafety& safety() const { return safety_; }
private:
    autonomy::navigation::GeometrySafety safety_;  ///< Snapshot geometry and effective footprint.
    std::uint64_t revision_;  ///< Source geometric validation revision.
    double influence_padding_;  ///< Dirty-region influence radius in meters.
    bool check_lattice_ = true;  ///< Whether the costmap occupancy sweep runs.
};
}  // namespace autonomy::planning::planner::vista
