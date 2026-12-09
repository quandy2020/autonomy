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
 * @file edge_admission.cpp
 * @brief Admit or reject one candidate visibility chord against a snapshot.
 */
#include "autonomy/planning/planner/far_planner/edge_admission.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"
#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

EdgeAdmission::EdgeAdmission(VisibilityGraph* graph,
                             const std::vector<OrderedContour>& contours,
                             const EdgeValidator& validator,
                             const TerrainPlanner* terrain, DynamicGraph* dynamic,
                             unsigned confirmation_votes, double chord_sample_step,
                             const SurfaceOptions& surface, double project_distance)
    : graph_(graph),
      contours_(contours),
      validator_(validator),
      terrain_(terrain),
      dynamic_(dynamic),
      confirmation_votes_(confirmation_votes),
      chord_sample_step_(chord_sample_step),
      surface_(surface),
      project_distance_(project_distance) {
    contour_by_id_.reserve(contours_.size());
    for (const auto& contour : contours_) {
        contour_by_id_[contour.id] = &contour;
    }
}

VisibilityEdge EdgeAdmission::Validate(NodeId a, const Pose2d& from, NodeId b,
                                       const Pose2d& to) const {
    const auto& node_a = graph_->nodes.at(a);
    const auto& node_b = graph_->nodes.at(b);
    const bool chain_eligible =
        node_a.contour_id && node_a.contour_id == node_b.contour_id &&
        node_a.direct != ContourDirect::kPillar;

    /*
     * FAR connects contour chains through polygon checks; the occupancy
     * sweep is skipped for these chords so a ring vertex can reach its
     * neighbour on the mapped edge.
     */
    /*
     * FAR ContourGraph::IsCTNodesConnectFromContour admits two vertices of the
     * same contour on a polygon test alone; the ring chord necessarily passes
     * close to the surface it belongs to. The occupancy sweep stays for every
     * free-space shortcut.
     */
    /*
     * FAR keeps two kinds of connection. A free-space shortcut must be visible
     * in the occupancy and must leave each vertex inside its surface wedge. A
     * contour-chain link between consecutive vertices only needs the polygon
     * test: DynamicGraph::AddPolygonContour never runs IsInDirectConstraint,
     * which is what lets the graph follow an obstacle outline.
     */
    bool chain_adjacent = false;
    if (chain_eligible) {
        const auto contour = contour_by_id_.find(node_a.contour_id);
        chain_adjacent = contour != contour_by_id_.end() &&
                         ContourGraph::ChainWithinChord(*contour->second, a, b,
                                                        surface_.near_distance);
    }
    /*
     * FAR ContourGraph::IsPointsConnectFreePolygon certifies a chord against
     * the extracted polygons only. The occupancy lattice cannot serve here:
     * every contour vertex sits on the obstacle surface, so a lattice sweep
     * rejects essentially every chord that touches the wall it belongs to.
     * The published route is certified separately in GraphPlanner.
     */
    auto checked = validator_.PolygonOnly(a, from, b, to);
    const auto& map = validator_.safety().map();
    const double length = autonomy::navigation::Distance(from, to);
    Pose2d check_from = from;
    Pose2d check_to = to;
    if (project_distance_ > 0.0 && length > 1e-9) {
        const double trim = std::min(0.4 * length, project_distance_);
        if (length > 2.0 * trim) {
            const double ux = (to.x - from.x) / length;
            const double uy = (to.y - from.y) / length;
            check_from = {from.x + ux * trim, from.y + uy * trim, from.yaw};
            check_to = {to.x - ux * trim, to.y - uy * trim, to.yaw};
        }
    }
    /*
     * EdgeValidator already performed the occupancy/footprint sweep.
     * SegmentClear here is polygon-only, avoiding a second full lattice walk.
     */
    if (checked.valid &&
        !PolygonGeometry::VisibleThrough(check_from, check_to, graph_->polygons)) {
        checked.valid = false;
    }

    /*
     * FAR IsConvexConnect and IsInDirectConstraint: two concave vertices
     * never connect, and every contour vertex only leaves within its two
     * surface wedges. Free nodes (start, goal, navpoints) carry no surface
     * and therefore bypass both rules.
     */
    if (checked.valid && !chain_adjacent && node_a.surface.valid &&
        node_b.surface.valid && node_a.direct == ContourDirect::kConcave &&
        node_b.direct == ContourDirect::kConcave) {
        checked.valid = false;
    }
    if (checked.valid && !chain_adjacent && node_a.surface.valid) {
        const double distance = autonomy::navigation::Distance(from, to);
        const double noise = ContourGraph::AngleNoiseForDistance(
            distance, surface_.near_distance, surface_.angle_noise);
        if (!ContourGraph::LeavesSurface(to.x - from.x, to.y - from.y, node_a.surface,
                                         node_a.direct, std::cos(noise))) {
            checked.valid = false;
        }
    }
    if (checked.valid && !chain_adjacent && node_b.surface.valid) {
        const double distance = autonomy::navigation::Distance(from, to);
        const double noise = ContourGraph::AngleNoiseForDistance(
            distance, surface_.near_distance, surface_.angle_noise);
        if (!ContourGraph::LeavesSurface(from.x - to.x, from.y - to.y, node_b.surface,
                                         node_b.direct, std::cos(noise))) {
            checked.valid = false;
        }
    }
    if (node_a.contour_id && node_a.contour_id == node_b.contour_id &&
        node_a.direct != ContourDirect::kPillar) {
        checked.contour_candidate = true;
        /*
         * FAR IsCTNodesConnectFromContour uses kNearDist (robot_dim), not
         * the dynamic-graph near-set radius. surface_.near_distance is
         * exactly 2 * robot_radius in the route planner.
         */
        const auto contour = contour_by_id_.find(node_a.contour_id);
        if (contour != contour_by_id_.end()) {
            checked.contour_edge = ContourGraph::ChainWithinChord(
                *contour->second, a, b, surface_.near_distance);
        }
    }
    if (terrain_ && terrain_->HasEvidence()) {
        checked.terrain_checked = true;
        if (checked.valid && !terrain_->SegmentFeasible(from, to)) checked.valid = false;
        checked.vertical_clearance = MinimumVerticalClearance(from, to);
    }
    return checked;
}

void EdgeAdmission::ApplyVotes(VisibilityEdge* edge, bool geometric,
                              const VisibilityEdge* previous, bool new_observation) const {
    if (previous) {
        edge->confirmations = previous->confirmations;
        edge->rejections = previous->rejections;
        edge->blocked_streak = previous->blocked_streak;
        edge->votes = previous->votes;
        edge->vote_count = previous->vote_count;
        edge->vote_head = previous->vote_head;
        edge->vote_sum = previous->vote_sum;
        if (edge->contour_candidate && previous->contour_candidate) {
            edge->contour_votes = previous->contour_votes;
            edge->contour_count = previous->contour_count;
            edge->contour_head = previous->contour_head;
            edge->contour_sum = previous->contour_sum;
        }
    }
    if (dynamic_) {
        if (!previous || new_observation) {
            dynamic_->RecordVote(edge, geometric);
            if (edge->contour_candidate) {
                dynamic_->RecordContourVote(edge, geometric && edge->contour_edge);
            }
        }
        edge->valid = geometric && dynamic_->VoteMajority(*edge, false) &&
            !dynamic_->Deleted(*edge) &&
            (!edge->contour_candidate || dynamic_->ContourMajority(*edge, true));
        return;
    }
    if (!previous || new_observation) {
        edge->confirmations = geometric ? edge->confirmations + 1 : 0;
        edge->rejections = geometric ? 0 : edge->rejections + 1;
        edge->blocked_streak = geometric ? 0 : edge->blocked_streak + 1;
    }
    edge->valid = geometric && edge->confirmations >= confirmation_votes_;
}

void EdgeAdmission::ApplyTrajectory(VisibilityEdge* edge, const Pose2d& from,
                                    const Pose2d& to) const {
    if (!dynamic_ || !dynamic_->InTrajectoryCorridor(from, to)) return;
    edge->trajectory_edge = true;
}

double EdgeAdmission::MinimumVerticalClearance(const Pose2d& from,
                                               const Pose2d& to) const {
    const double length = autonomy::navigation::Distance(from, to);
    const int samples =
        std::max(1, static_cast<int>(std::ceil(length / chord_sample_step_)));
    double minimum = std::numeric_limits<double>::infinity();
    for (int i = 0; i <= samples; ++i) {
        const double t = static_cast<double>(i) / samples;
        minimum = std::min(minimum, terrain_->VerticalClearance(
            {from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t, 0.0}));
    }
    return minimum;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
