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
 * @class autonomy::planning::planner::far_planner::GraphPlanner
 * @file graph_planner.hpp
 * @brief FAR GraphPlanner: PathToGoal over a frozen visibility-graph snapshot.
 */
#pragma once

#include <bitset>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <tuple>
#include <vector>

#include "autonomy/planning/planner/far_planner/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Search a checked route on one immutable graph snapshot.
 * @details FarRoutePlanner owns the graph and serializes updates. This class
 *          is FAR GraphPlanner: start escape, goal adjust, momentum reuse,
 *          Dijkstra, traversability BFS, goal-edge votes and grid fallback. */
class GraphPlanner {
public:
    /**
     * @brief Find a route on a paired immutable map, validator and graph snapshot.
     * @param[in] graph Accepted visibility graph.
     * @param[in] map Snapshot used to build the graph and validator.
     * @param[in] geometry Shared geometry checker built for this exact map.
     * @param[in] options Route policy captured with the graph.
     * @param[in] start Requested start in the map frame.
     * @param[in] goal Requested goal in the map frame.
     * @param[in] canceled Optional cancellation predicate.
     * @param[in] has_scan_overlay True when fresh scan occupancy requires full endpoint checks.
     * @return A complete route, a partial approach, or an unsuccessful or canceled result.
     */
    FarRoute PathToGoal(const VisibilityGraph& graph, const perception::MapReadView& map,
                        const std::shared_ptr<const EdgeValidator>& geometry,
                        const FarRoutePlannerOptions& options,
                        const Pose2d& start, const Pose2d& goal,
                        const std::function<bool()>& canceled, bool has_scan_overlay = false) const;

    /**
     * @brief Drop FAR goal-edge vote windows (epoch change).
     */
    void ClearGoalVotes();

    /**
     * @brief Drop the last verified path used by momentum navigation.
     */
    void ClearMomentum();

private:
    /**
     * @brief FAR goal-edge vote window, keyed by goal cell and vertex.
     */
    struct GoalVoteWindow {
        // 1 admitted, 0 blocked.
        std::bitset<kMaximumVoteWindow> votes{};

        // Occupied slots.
        unsigned char count = 0;

        // Next slot.
        unsigned char head = 0;

        // Admitted votes.
        unsigned sum = 0;
        std::uint64_t observation_revision = 0;
    };
    /**
     * @brief Quantized goal identity used by the vote cache.
     */
    using GoalKey = std::tuple<std::uint64_t, long long, long long>;

    /**
     * @brief Update one goal-edge vote at most once per observation revision.
     * @param[in] key Map epoch and quantized goal coordinates.
     * @param[in] node Candidate goal-connection node.
     * @param[in] admitted Result of the current geometry check.
     * @param[in] votes_size Configured vote window capacity.
     * @param[in] observation_revision Revision of the snapshot supplying the observation.
     * @return True when the resulting window meets the goal-edge vote threshold.
     */
    bool VoteGoalConnection(const GoalKey& key, NodeId node, bool admitted,
                            unsigned votes_size, std::uint64_t observation_revision) const;

    /**
     * @brief Find a safe nearby search origin for a start with insufficient clearance.
     * @param[in] map Immutable geometry view.
     * @param[in] validator Checker for that view.
     * @param[in] start Requested route origin.
     * @return The nearest eligible anchor, or std::nullopt when none exists.
     */
    static std::optional<Pose2d> FindStartAnchor(const perception::MapReadView& map,
                                                 const EdgeValidator& validator,
                                                 const Pose2d& start);

    /**
     * @brief Collapse a dense path into the visibility-graph waypoint chain.
     * @details A grid fallback or a contour-following graph route visits one
     *          cell per step, which reads as a staircase hugging the wall. FAR
     *          publishes the same geometry as long chords between the vertices
     *          that actually turn. Pull each waypoint as far forward as the
     *          footprint checker allows so the drawn route is the chord chain
     *          the planner really certified.
     * @param[in] path Ordered poses from start to goal.
     * @param[in] validator Footprint checker bound to the current snapshot.
     * @return Shortened pose chain; the first and last pose never move.
     */
    static std::vector<Pose2d> ShortcutPath(const std::vector<Pose2d>& path,
                                            const EdgeValidator& validator);

    /**
     * @brief Find a safe goal near a blocked or unknown target.
     * @param[in] map Immutable geometry view.
     * @param[in] validator Checker for that view.
     * @param[in] goal Requested destination.
     * @param[in] radius Maximum displacement from the goal, in metres.
     * @return The closest eligible pose inside the radius, or std::nullopt.
     */
    static std::optional<Pose2d> FindAdjustedGoal(const perception::MapReadView& map,
                                                  const EdgeValidator& validator,
                                                  const Pose2d& goal, double radius);

    // Protect the goal vote cache.
    mutable std::mutex goal_votes_mutex_;

    // FAR goal votes.
    mutable std::map<GoalKey, std::map<NodeId, GoalVoteWindow>> goal_votes_;

    // Protect the last verified path.
    mutable std::mutex momentum_mutex_;

    // Last verified route.
    mutable std::vector<Pose2d> recorded_path_;

    // Goal of the recorded route.
    mutable Pose2d last_goal_;

    // Start of the recorded route.
    mutable Pose2d last_start_;

    // Observation revision of the cached route.
    mutable std::uint64_t momentum_revision_ = 0;

    // Consecutive momentum reuses.
    mutable unsigned momentum_counter_ = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
