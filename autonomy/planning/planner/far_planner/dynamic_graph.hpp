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
 * @class autonomy::planning::planner::far_planner::DynamicGraph
 * @file dynamic_graph.hpp
 * @brief FAR dynamic-graph policy: near/wide sets, vote windows and trajectory links.
 * @details Owns no graph storage. It decides how observations become retained
 *          connections and how a traversed corridor keeps its links admitted.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <vector>

#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief FAR DynamicGraphParams expressed as native native options.
 */
struct DynamicGraphOptions {
    // Window size of FAR polygon/contour vote queues.
    unsigned votes_size = kDefaultVoteWindow;

    // Stable observations before finalizing a flag.
    unsigned finalize_votes = 2;

    // Consecutive blocked observations before removal.
    unsigned deletion_votes = kDefaultDeletionVotes;

    // Near navigation set radius, metres.
    double near_distance = kDefaultNearDistance;

    // Wide near set radius, metres.
    double wide_distance = kDefaultWideDistance;

    // Corridor radius of the traversed path, metres.
    double trajectory_radius = 1.0;

    // Minimum contour perimeter for a frontier vertex.
    double frontier_perimeter = 2.0;

    // Consecutive contour misses before a vertex is cleared. Declared last so
    // older positional aggregate initialisers keep their original meaning.
    unsigned clear_votes = kDefaultClearVotes;
};

/**
 * @brief Snapshot counters describing the current dynamic-graph view.
 */
struct DynamicGraphStats {
    // Nodes inside the wide set.
    std::size_t active_nodes = 0;

    // Nodes inside the near set.
    std::size_t near_nodes = 0;

    // Frontier vertices inside the wide set.
    std::size_t frontier_nodes = 0;

    // Admitted edges inside the traversed corridor.
    std::size_t trajectory_edges = 0;
};

/**
 * @brief Vote and locality policy shared by graph updates and route queries.
 * @details Near/wide membership reproduces FAR update locality. The planner
 *          still revalidates retained edges, because the native port owns an
 *          offline graph view instead of FAR's rolling local window. */
class DynamicGraph {
public:
    /**
     * @brief Create a dynamic edge-voting and locality policy.
     * @param[in] options Vote window, frontier thresholds, and locality distances.
     */
    explicit DynamicGraph(DynamicGraphOptions options = {});

    /**
     * @brief Store the robot position for locality queries.
     * @param[in] pose Current robot pose in the graph frame.
     */
    void SetRobotPose(const Pose2d& pose);

    /**
     * @return Last installed robot position.
     */
    Pose2d robot_pose() const { return robot_pose_; }

    /**
     * @brief Check membership in the near neighborhood.
     * @param[in] point Query pose in the graph frame.
     * @return True within the configured range, or when no robot pose has been set.
     */
    bool InLocalRange(const Pose2d& point) const;

    /**
     * @brief Check membership in the wide neighborhood.
     * @param[in] point Query pose in the graph frame.
     * @return True within the configured range, or when no robot pose has been set.
     */
    bool InWideRange(const Pose2d& point) const;

    /**
     * @brief Summarize graph topology and robot-local edge or node counts.
     * @param[in] graph Visibility graph to inspect.
     * @return Current statistics for the supplied graph and robot pose.
     */
    DynamicGraphStats Analyze(const VisibilityGraph& graph) const;

    /**
     * @brief Record a positive polygon-edge vote.
     * @param[in,out] edge Edge holding the vote window. Null has no effect.
     */
    void Confirm(VisibilityEdge* edge) const;

    /**
     * @brief Record a negative polygon-edge vote.
     * @param[in,out] edge Edge holding the vote window. Null has no effect.
     */
    void Reject(VisibilityEdge* edge) const;

    /**
     * @brief Append one polygon vote and evict the oldest vote when full.
     * @param[in,out] edge Edge holding the vote window. Null has no effect.
     * @param[in] valid True for an accepted observation.
     */
    void RecordVote(VisibilityEdge* edge, bool valid) const;

    /**
     * @brief Append one contour vote and evict the oldest vote when full.
     * @param[in,out] edge Edge holding the vote window. Null has no effect.
     * @param[in] valid True for an accepted observation.
     */
    void RecordContourVote(VisibilityEdge* edge, bool valid) const;

    /**
     * @brief Evaluate the contour vote window.
     * @param[in] edge Edge holding the retained votes.
     * @param[in] strict Select the one-third threshold instead of the half threshold.
     * @return True when accepted votes exceed the selected threshold.
     */
    bool ContourMajority(const VisibilityEdge& edge, bool strict = true) const;

    /**
     * @brief Evaluate the polygon vote window.
     * @param[in] edge Edge holding the retained votes.
     * @param[in] strict Select the one-third threshold instead of the half threshold.
     * @return True when accepted votes exceed the selected threshold.
     */
    bool VoteMajority(const VisibilityEdge& edge, bool strict = false) const;

    /**
     * @brief Test the ordinary polygon-edge vote decision.
     * @param[in] edge Edge holding the polygon vote window.
     * @return True when accepted votes exceed half of the retained votes.
     */
    bool Admitted(const VisibilityEdge& edge) const;

    /**
     * @brief Check whether a nonempty polygon vote window has lost its majority.
     * @param[in] edge Edge holding the polygon vote window.
     * @return True when at least one vote exists and the edge lacks a positive majority.
     */
    bool Deleted(const VisibilityEdge& edge) const;

    /**
     * @brief Replace the measured traversal corridor.
     * @param[in] path Ordered measured poses in the graph frame. Empty clears the corridor.
     */
    void RecordTraversal(const std::vector<Pose2d>& path);

    /**
     * @brief Check both chord endpoints and midpoint against the traversal corridor.
     * @param[in] a First chord endpoint.
     * @param[in] b Second chord endpoint.
     * @return True when all checked positions fall within the corridor.
     */
    bool InTrajectoryCorridor(const Pose2d& a, const Pose2d& b) const;

    /**
     * @brief Update the retained frontier observation window for one vertex.
     * @param[in] id Graph vertex ID.
     * @param[in] observed Latest frontier observation.
     * @return True when the window has enough observations and a positive majority.
     */
    bool UpdateFrontier(NodeId id, bool observed);

    /**
     * @brief Drop frontier vote history (graph reset or epoch change).
     */
    void ClearFrontierVotes();

    /**
     * @return True when the last traversal corridor is non-empty.
     */
    bool HasTraversal() const { return !traversal_.empty(); }

    /**
     * @brief Drop traversal links; retained vote counters live on the edges.
     */
    void ClearTraversal();

    /**
     * @brief Copy near-set parameters so callers can test locality without locking.
     */
    struct Locality {
        // Whether near-set membership is defined.
        bool has_robot = false;

        // Last installed robot pose.
        Pose2d robot;

        // Near-set radius, metres.
        double near_distance = 0.0;
    };

    /**
     * @brief Snapshot of robot pose and near radius; one lock.
     */
    Locality SnapshotLocality() const;

    /**
     * @brief Check whether the robot has moved far enough to insert a navigation point.
     * @param[in] clear_distance Minimum displacement in metres.
     * @return True when a valid robot pose requires a first point or exceeds the displacement limit.
     */
    bool IsInternavNecessary(double clear_distance) const;

    /**
     * @brief Remember the latest navigation point for future insertion checks.
     * @param[in] pose Accepted navigation-point pose.
     * @param[in] id Stable graph vertex ID.
     */
    void CommitInternav(const Pose2d& pose, NodeId id);

    /**
     * @brief Drop internav tracking after a graph reset.
     */
    void ClearInternav();

    /**
     * @return Identity of the last internav vertex, or 0.
     */
    NodeId internav_id() const;

    /**
     * @return Configured dynamic-graph options.
     */
    const DynamicGraphOptions& options() const { return options_; }

private:
    /**
     * @brief Near-set test; caller already holds mutex_.
     */
    bool InLocalRangeLocked(const Pose2d& point) const;
    /**
     * @brief Wide-set test; caller already holds mutex_.
     */
    bool InWideRangeLocked(const Pose2d& point) const;
    /**
     * @brief Corridor test; caller already holds mutex_.
     */
    bool InTrajectoryCorridorLocked(const Pose2d& a, const Pose2d& b) const;

    // Serialize pose, corridor and diagnostics access.
    mutable std::mutex mutex_;

    // Vote and locality limits.
    DynamicGraphOptions options_;

    // Last installed robot position.
    Pose2d robot_pose_{};

    // Whether near/wide membership is meaningful.
    bool has_robot_pose_ = false;

    // Last traversed corridor in world coordinates.
    std::vector<Pose2d> traversal_;

    // FAR frontier vote windows.
    std::map<NodeId, std::deque<std::uint8_t>> frontier_votes_;

    // Last internav vertex position.
    Pose2d internav_pose_{};

    // Last internav identity; 0 means none.
    NodeId internav_id_ = 0;

    // Whether an internav vertex has been committed.
    bool has_internav_ = false;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
