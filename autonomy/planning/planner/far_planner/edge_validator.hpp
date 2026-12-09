/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @class autonomy::planning::planner::far_planner::EdgeValidator
 * @file edge_validator.hpp
 * @brief Snapshot-bound route geometry checks with one robot footprint inflation.
 */
#pragma once
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"
#include "autonomy/common/navigation/safety.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
/**
 * @brief Validate poses and chords against one immutable route-model snapshot.
 */
class EdgeValidator {
public:
    /**
     * @brief Build footprint and height checks for one immutable snapshot.
     * @param[in] map Map view, including whether footprint inflation already applies.
     * @param[in] options Robot footprint, clearance and unknown-cell policy.
     * @param[in] check_lattice False to skip the occupancy sweep for polygon-only admission.
     */
    EdgeValidator(const perception::MapReadView& map, autonomy::navigation::SafetyOptions options,
                  bool check_lattice = true);
    /**
     * @brief Check the pose footprint and available height evidence.
     * @param[in] pose Candidate pose in the map frame.
     * @return True when the geometry model accepts the pose.
     */
    bool PoseSafe(const Pose2d& pose) const;
    /**
     * @brief Check whether a route may start at a pose with a small clearance deficit.
     * @param[in] pose Candidate route start in the map frame.
     * @return True when the pose passes or its clearance deficit is within the start allowance.
     */
    bool StartEscapable(const Pose2d& pose) const;
    /**
     * @brief Certify a chord in both directions.
     * @param[in] a First graph node ID.
     * @param[in] from First endpoint in the map frame.
     * @param[in] b Second graph node ID.
     * @param[in] to Second endpoint in the map frame.
     * @param[in] project_distance Inward trim in metres. Zero checks the full chord.
     * @return Edge with clearance, influence bounds, validation revision and admission result.
     */
    VisibilityEdge Validate(NodeId a, const Pose2d& from, NodeId b, const Pose2d& to,
                            double project_distance = 0.0) const;

    /**
     * @brief Certify a published chord with the full robot footprint.
     * @details Graph chords use the obstacle surface so the visibility graph
     *          stays connected along walls. The polyline handed to the
     *          controller needs the footprint certificate instead: a path that
     *          grazes a wall cannot be tracked.
     * @param[in] a First identity (diagnostics only).
     * @param[in] from First endpoint in the map frame.
     * @param[in] b Second identity (diagnostics only).
     * @param[in] to Second endpoint in the map frame.
     * @return Edge with the footprint clearance verdict.
     */
    VisibilityEdge ValidateFootprint(NodeId a, const Pose2d& from, NodeId b,
                                     const Pose2d& to) const;
    /**
     * @brief Construct an edge record for subsequent polygon validation.
     * @param[in] a First graph node ID.
     * @param[in] from First endpoint in the map frame.
     * @param[in] b Second graph node ID.
     * @param[in] to Second endpoint in the map frame.
     * @return Edge with influence bounds and revision, without an occupancy certificate.
     */
    VisibilityEdge PolygonOnly(NodeId a, const Pose2d& from, NodeId b, const Pose2d& to) const;
    /**
     * @brief Expose the same geometry model to independent grid routing.
     */
    const autonomy::navigation::GeometrySafety& safety() const { return safety_; }
private:

    // Snapshot geometry and effective footprint.
    autonomy::navigation::GeometrySafety safety_;

    /*
     * Chords follow FAR ContourGraph::IsPointsConnectFreePolygon: visibility
     * against the measured occupancy, with the robot footprint handled by the
     * execution layer. Checking the full footprint here rejects every chord
     * that passes within one radius of a wall, which fragments the graph.
     */
    autonomy::navigation::GeometrySafety chord_safety_;

    // Source geometric validation revision.
    std::uint64_t revision_;

    // Dirty-region influence radius in meters.
    double influence_padding_;

    // Whether the costmap occupancy sweep runs.
    bool check_lattice_ = true;
};
}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
