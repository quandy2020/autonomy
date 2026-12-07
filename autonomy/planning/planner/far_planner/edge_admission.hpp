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
 * @class autonomy::planning::planner::far_planner::EdgeAdmission
 * @file edge_admission.hpp
 * @brief Admit or reject one candidate visibility chord against a snapshot.
 * @details Owns polygon, contour-surface and terrain checks plus the FAR vote
 *          policy. GraphUpdater only sequences observations.
 */
#pragma once

#include <unordered_map>
#include <vector>

#include "autonomy/planning/planner/far_planner/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/edge_validator.hpp"
#include "autonomy/planning/planner/far_planner/terrain_planner.hpp"
#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief FAR DynamicGraph connection tests applied to one candidate chord.
 */
class EdgeAdmission {
public:
    /**
     * @brief Bind chord admission to one graph update and its geometry checks.
     * @param[in] graph Borrowed graph supplying node metadata and polygons.
     * @param[in] contours Ordered contour chains for this update.
     * @param[in] validator Checker for the accepted map view.
     * @param[in] terrain Optional measured terrain constraint.
     * @param[in] dynamic Optional dynamic vote and corridor policy.
     * @param[in] confirmation_votes Required valid observations without a dynamic policy.
     * @param[in] chord_sample_step Terrain sampling interval, in metres.
     * @param[in] surface Surface direction constraints.
     * @param[in] project_distance Endpoint trim distance in metres. Zero checks the full chord.
     */
    EdgeAdmission(VisibilityGraph* graph, const std::vector<OrderedContour>& contours,
                  const EdgeValidator& validator, const TerrainPlanner* terrain,
                  DynamicGraph* dynamic, unsigned confirmation_votes,
                  double chord_sample_step, const SurfaceOptions& surface,
                  double project_distance);

    /**
     * @brief Check one chord against footprint, contour and available terrain evidence.
     * @param[in] a First graph node ID.
     * @param[in] from First endpoint in the map frame.
     * @param[in] b Second graph node ID.
     * @param[in] to Second endpoint in the map frame.
     * @return Edge geometry and the current geometric validity decision.
     */
    VisibilityEdge Validate(NodeId a, const Pose2d& from, NodeId b, const Pose2d& to) const;

    /**
     * @brief Apply available evidence to an edge vote window and compute admission.
     * @param[in,out] edge Revalidated edge receiving its vote state and admission flag.
     * @param[in] geometric Result of the current geometric check.
     * @param[in] previous Optional prior record for the same edge identity.
     * @param[in] new_observation True when this update may advance the retained window.
     * @details A failed current geometry check vetoes routing regardless of historical votes.
     */
    void ApplyVotes(VisibilityEdge* edge, bool geometric, const VisibilityEdge* previous = nullptr,
                    bool new_observation = true) const;

    /**
     * @brief Annotate an edge that lies inside the measured traversal corridor.
     * @param[in,out] edge Edge whose trajectory flag can be set; validity is unchanged.
     * @param[in] from First chord endpoint.
     * @param[in] to Second chord endpoint.
     */
    void ApplyTrajectory(VisibilityEdge* edge, const Pose2d& from, const Pose2d& to) const;

private:
    /**
     * @brief Sample floor-to-ceiling clearance along the chord.
     * @param[in] from First chord endpoint.
     * @param[in] to Second chord endpoint.
     * @return Minimum sampled gap, in metres.
     */
    double MinimumVerticalClearance(const Pose2d& from, const Pose2d& to) const;

    // Graph providing polygons and node metadata.
    VisibilityGraph* graph_;

    // Ordered chains of this pass.
    const std::vector<OrderedContour>& contours_;

    // O(1) contour id lookup used by every candidate chord.
    std::unordered_map<std::uint64_t, const OrderedContour*> contour_by_id_;

    // Snapshot-bound geometry checks.
    const EdgeValidator& validator_;

    // Optional measured terrain evidence.
    const TerrainPlanner* terrain_;

    // Optional vote and corridor policy.
    DynamicGraph* dynamic_;

    // Valid observations required for admission.
    unsigned confirmation_votes_;

    // Terrain sampling step, metres.
    double chord_sample_step_;

    // FAR contour geometry constants.
    SurfaceOptions surface_;

    // FAR ReprojectEdge trim, metres.
    double project_distance_ = 0.0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
