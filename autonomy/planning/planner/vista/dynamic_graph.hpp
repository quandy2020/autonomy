/* Copyright 2026 The Openbot Authors. */
/**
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

#include "autonomy/planning/planner/vista/visibility_graph.hpp"
#include "autonomy/planning/planner/vista/vista_constants.hpp"

namespace autonomy::planning::planner::vista {

/** @brief FAR DynamicGraphParams expressed as native native options. */
struct DynamicGraphOptions {
    unsigned votes_size = kDefaultVoteWindow;  ///< Window size of FAR polygon/contour vote queues.
    unsigned finalize_votes = 2;  ///< Stable observations before finalizing a flag.
    unsigned deletion_votes = kDefaultDeletionVotes;  ///< Consecutive blocked observations before removal.
    double near_distance = kDefaultNearDistance;  ///< Near navigation set radius, metres.
    double wide_distance = kDefaultWideDistance;  ///< Wide near set radius, metres.
    double trajectory_radius = 1.0;  ///< Corridor radius of the traversed path, metres.
    double frontier_perimeter = 2.0;  ///< Minimum contour perimeter for a frontier vertex.
};

/** @brief Snapshot counters describing the current dynamic-graph view. */
struct DynamicGraphStats {
    std::size_t active_nodes = 0;  ///< Nodes inside the wide set.
    std::size_t near_nodes = 0;  ///< Nodes inside the near set.
    std::size_t frontier_nodes = 0;  ///< Frontier vertices inside the wide set.
    std::size_t trajectory_edges = 0;  ///< Admitted edges inside the traversed corridor.
};

/**
 * @brief Vote and locality policy shared by graph updates and route queries.
 * @details Near/wide membership reproduces FAR update locality. The planner
 *          still revalidates retained edges, because Vista owns an offline
 *          graph view instead of FAR's rolling local window.
 */
class DynamicGraph {
public:
    /** @brief Validate the vote and locality limits. */
    explicit DynamicGraph(DynamicGraphOptions options = {});

    /** @brief Install the robot position used by near/wide membership. */
    void SetRobotPose(const Pose2d& pose);

    /** @return Last installed robot position. */
    Pose2d robot_pose() const { return robot_pose_; }

    /** @brief FAR near set membership. */
    bool InLocalRange(const Pose2d& point) const;

    /** @brief FAR wide near set membership. */
    bool InWideRange(const Pose2d& point) const;

    /** @brief Count near, wide and frontier membership of one graph snapshot. */
    DynamicGraphStats Analyze(const VisibilityGraph& graph) const;

    /** @brief Record one geometrically valid observation of an edge. */
    void Confirm(VisibilityEdge* edge) const;

    /** @brief Record one blocked observation of an edge. */
    void Reject(VisibilityEdge* edge) const;

    /** @brief Push one observation into the FAR vote window. */
    void RecordVote(VisibilityEdge* edge, bool valid) const;

    /** @brief Push one observation into the FAR contour vote window. */
    void RecordContourVote(VisibilityEdge* edge, bool valid) const;

    /** @brief FAR contour majority, strict factor 3 by default. */
    bool ContourMajority(const VisibilityEdge& edge, bool strict = true) const;

    /**
     * @brief FAR IsVoteTrue over the retained window.
     * @param strict Use FAR's 2/3 factor instead of the balanced 1/2 factor.
     */
    bool VoteMajority(const VisibilityEdge& edge, bool strict = false) const;

    /** @return True when the edge carries enough confirmations for admission. */
    bool Admitted(const VisibilityEdge& edge) const;

    /** @return True when the edge carries enough rejections for deletion. */
    bool Deleted(const VisibilityEdge& edge) const;

    /**
     * @brief FAR trajectory_connects: remember the corridor the robot actually drove.
     * @details Links inside this corridor stay admitted after a map refresh,
     *          because the platform has already traversed the same space.
     */
    void RecordTraversal(const std::vector<Pose2d>& path);

    /** @return True when both endpoints lie in the recorded traversal corridor. */
    bool InTrajectoryCorridor(const Pose2d& a, const Pose2d& b) const;

    /**
     * @brief FAR frontier_votes: one observation per update, majority vote.
     * @return Stable frontier flag; false until the window is full.
     */
    bool UpdateFrontier(NodeId id, bool observed);

    /** @brief Drop frontier vote history (graph reset or epoch change). */
    void ClearFrontierVotes();

    /** @return True when the last traversal corridor is non-empty. */
    bool HasTraversal() const { return !traversal_.empty(); }

    /** @brief Drop traversal links; retained vote counters live on the edges. */
    void ClearTraversal();

    /** @return Configured dynamic-graph options. */
    const DynamicGraphOptions& options() const { return options_; }

private:
    /** @brief Near-set test; caller already holds mutex_. */
    bool InLocalRangeLocked(const Pose2d& point) const;
    /** @brief Wide-set test; caller already holds mutex_. */
    bool InWideRangeLocked(const Pose2d& point) const;
    mutable std::mutex mutex_;  ///< Serialize pose, corridor and diagnostics access.
    DynamicGraphOptions options_;  ///< Vote and locality limits.
    Pose2d robot_pose_{};  ///< Last installed robot position.
    bool has_robot_pose_ = false;  ///< Whether near/wide membership is meaningful.
    std::vector<Pose2d> traversal_;  ///< Last traversed corridor in world coordinates.
    std::map<NodeId, std::deque<std::uint8_t>> frontier_votes_;  ///< FAR frontier vote windows.
};

}  // namespace autonomy::planning::planner::vista
