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
 * @file route_planner.hpp
 * @brief Native session that runs the FAR hierarchy and encodes a route.
 *
 * Also defines FarRoute, the path and graph evidence returned by one query.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_ROUTE_PLANNER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_ROUTE_PLANNER_HPP_

#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/msgs/geometry_msgs/visibility_graph.pb.h>
#include <automsgs/msgs/visualization_msgs/polygon_array.pb.h>
#include <automsgs/srvs/get_plan.pb.h>

#include "autonomy/common/navigation/reachability.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/constants.hpp"
#include "autonomy/planning/planner/far_planner/options.hpp"
#include "autonomy/planning/planner/far_planner/graph/update_statistics.hpp"
#include "autonomy/planning/planner/far_planner/scheduler/scheduler.hpp"
#include "autonomy/planning/planner/far_planner/metrics.hpp"
#include "autonomy/planning/planner/far_planner/perception/boundary_publisher.hpp"
#include "autonomy/planning/planner/far_planner/perception/command_adapter.hpp"
#include "autonomy/planning/planner/far_planner/perception/graph_publisher.hpp"
#include "autonomy/planning/planner/far_planner/perception/odometry_adapter.hpp"
#include "autonomy/planning/planner/far_planner/perception/scan_handler_adapter.hpp"

namespace autolink {
class Node;
}  // namespace autolink

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

using FarMapEvidence = automsgs::srvs::GetPlan::GraphEvidence;

/**
 * @class autonomy::planning::planner::far_planner::FarRoute
 * @brief Path, goal status, and map evidence produced by one route query.
 *
 * Fields stay public because FarPlanner and RouteEncoder fill them by
 * assignment. `execution_verified` remains false; a successful route is a
 * planar connectivity certificate only.
 */
class FarRoute {
public:
    // Encoded nav_msgs/Path in the map frame.
    automsgs::msgs::nav_msgs::Path path;
    // Polyline length in meters.
    double length = 0;
    // Map epoch of the view used to plan this route.
    std::uint64_t map_epoch = 0;
    // Geometry revision of the view used to plan this route.
    std::uint64_t geometry_revision = 0;
    // True when the path has at least two poses.
    bool success = false;
    // Unused native fallback flag retained for callers.
    bool used_grid_fallback = false;
    // True when the query was canceled before a route was committed.
    bool canceled = false;
    // Always false; execution safety is outside the planner.
    bool execution_verified = false;
    // GetPlan evidence copied with the path.
    std::optional<FarMapEvidence> evidence;
    // True when the path is attemptable rather than free-nav.
    bool attempted = false;
    // Planar distance from the encoded endpoint to the requested goal.
    double attempted_distance = 0;
    // True when the encoded goal differs from the requested goal.
    bool goal_adjusted = false;
    // Planar distance between the encoded goal and the requested goal.
    double goal_adjust_distance = 0;
    // Encoded goal pose, including the requested final yaw when unadjusted.
    automsgs::msgs::geometry_msgs::PoseStamped goal_pose;
    // True when GraphPlanner reused a recorded momentum path.
    bool used_momentum = false;
    // True when the robot is within the FAR converge distance of the goal.
    bool reach_goal = false;
    // Observation revision of the graph snapshot used by this query.
    std::uint64_t observation_revision = 0;
};

/**
 * @class autonomy::planning::planner::far_planner::FarRoutePlanner
 * @brief Owns one Scheduler, observation caches, graph snapshots, and metrics.
 *
 * Update() and CreateRoute() are serialized by an internal mutex. Autolink
 * callbacks also take that mutex before ingesting clouds or odometry.
 */
class FarRoutePlanner {
public:
    /**
     * @brief Construct a session from route options and initialize Scheduler.
     * @param[in] options Safety, channel, and algorithm overrides.
     */
    explicit FarRoutePlanner(RoutePlannerOptions options = {});

    /**
     * @brief Construct a session that only overrides safety options.
     * @param[in] safety Native geometry safety used to derive robot size.
     */
    explicit FarRoutePlanner(autonomy::navigation::SafetyOptions safety);

    FarRoutePlanner(const FarRoutePlanner&) = delete;
    FarRoutePlanner& operator=(const FarRoutePlanner&) = delete;

    /**
     * @brief Destroy the session and release Scheduler runtime ownership.
     */
    ~FarRoutePlanner();

    /**
     * @brief Update the graph from a map view, using odometry or the map center.
     * @param[in] map Immutable occupancy view.
     * @return Vertex and edge deltas for this update.
     */
    GraphUpdateStatistics Update(const perception::MapReadView& map);

    /**
     * @brief Update the graph from a map view and an explicit robot pose.
     * @param[in] map Immutable occupancy view.
     * @param[in] robot Planar robot pose.
     * @param[in] robot_z Optional robot height; omitted values use vehicle height.
     * @return Vertex and edge deltas for this update.
     */
    GraphUpdateStatistics Update(const perception::MapReadView& map,
                            const autonomy::navigation::Pose2d& robot,
                            std::optional<double> robot_z = std::nullopt);

    /**
     * @brief Search and encode a route on the current graph.
     *
     * The start pose is ingested, the graph is updated, then Scheduler plans
     * to the goal. A path with fewer than two vertices is treated as failure.
     *
     * @param[in] start Planar start pose.
     * @param[in] goal Planar goal pose.
     * @param[in] canceled Optional cancellation predicate.
     * @param[in] start_z Optional start height.
     * @param[in] goal_z Optional goal height.
     * @return Native route; success requires at least two path poses.
     */
    FarRoute CreateRoute(const autonomy::navigation::Pose2d& start,
                         const autonomy::navigation::Pose2d& goal,
                         const std::function<bool()>& canceled = {},
                         std::optional<double> start_z = std::nullopt,
                         std::optional<double> goal_z = std::nullopt) const;

    /**
     * @brief Allow or reject unknown Costmap cells in the terrain fallback.
     * @param[in] allow True to treat unknown cells as free.
     */
    void SetAllowUnknown(bool allow);

    /** @brief Clear the shared FAR graph. Original `/reset_visibility_graph`. */
    void ResetGraph();

    /**
     * @brief Pause or resume graph updates.
     * @param[in] stop True to freeze vertex extraction.
     */
    void SetStopUpdate(bool stop);

    /**
     * @brief Switch attemptable / free-nav.
     * @param[in] attemptable True to leave free-nav.
     */
    void SetAttemptable(bool attemptable);

    /**
     * @brief Merge a decoded visibility graph.
     * @param[in] graph Encoded graph from GraphMessenger.
     */
    void ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph);

    /**
     * @brief Inject an odometry sample without an Autolink subscription.
     * @param[in] odom World-frame or TF-resolvable odometry.
     */
    void FeedOdom(const automsgs::msgs::nav_msgs::Odometry& odom);

    /** @return Copy of the last published visibility graph. */
    automsgs::msgs::geometry_msgs::Graph GraphSnapshot() const;
    /** @return Copy of the last published contour polygons. */
    automsgs::msgs::visualization_msgs::PolygonArray PolygonSnapshot() const;
    /** @return Shared graph snapshot, or null before the graph is ready. */
    std::shared_ptr<const automsgs::msgs::geometry_msgs::Graph> SharedGraph() const;
    /** @return Shared polygon snapshot, or null before the graph is ready. */
    std::shared_ptr<const automsgs::msgs::visualization_msgs::PolygonArray> SharedPolygons() const;

    /**
     * @brief Count unique undirected edges in an encoded graph.
     * @param[in] graph Encoded visibility graph.
     * @return Number of unique endpoint pairs.
     */
    static std::size_t CountEdges(const automsgs::msgs::geometry_msgs::Graph& graph);

    /** @return Graph evidence for the last accepted map, or empty. */
    std::optional<FarMapEvidence> Evidence() const;
    /** @return Observation revision incremented by each accepted update. */
    std::uint64_t ObservationRevision() const;
    /** @return Session counters for updates and queries. */
    PlannerMetrics Metrics() const;

    /**
     * @brief Replay a traversed path as successive graph updates.
     * @param[in] map_epoch Map epoch that must match the current view.
     * @param[in] path Finite planar poses to ingest.
     * @return false when the graph is not ready or the path is invalid.
     */
    bool RecordTraversal(std::uint64_t map_epoch,
                         const std::vector<autonomy::navigation::Pose2d>& path);

    /**
     * @brief Subscribe clouds, odometry, and commands on a PlannerServer node.
     *
     * A null node is treated as inject-only success. The node is owned by
     * PlannerServer and only borrowed here.
     *
     * @param[in] node PlannerServer Autolink node, or null.
     * @return false when a configured channel fails CreateReader or CreateWriter.
     */
    bool StartObservation(std::shared_ptr<autolink::Node> node);

    /** @return Mutable scan adapter used to inject clouds. */
    ScanHandlerAdapter& scan_handler() { return scan_feed_; }
    /** @return Scan adapter used to inject clouds. */
    const ScanHandlerAdapter& scan_handler() const { return scan_feed_; }

private:
    GraphUpdateStatistics UpdateMap(const perception::MapReadView& map,
                               const autonomy::navigation::Pose2d& center,
                               const std::optional<autonomy::navigation::Pose2d>& topology_robot,
                               std::optional<double> robot_z);
    void IngestPerception(const perception::MapReadView& map,
                          const autonomy::navigation::Pose2d& robot,
                          std::optional<double> robot_z) const;
    void PublishSnapshot(const perception::MapReadView& map) const;
    void RefreshGraph() const;
    void ApplyWorldFrame(const std::string& frame_id) const;
    std::string WorldFrame() const;
    void IngestRobot(const autonomy::navigation::Pose2d& pose,
                     std::optional<double> robot_z) const;
    void IngestOdomSample(const automsgs::msgs::nav_msgs::Odometry& odom) const;
    float ResolveHeight(std::optional<double> z) const;
    pcl::PointCloud<pcl::PointXYZI>::Ptr BuildTerrainCloud(
        const perception::MapReadView& map) const;
    SchedulerOptions MakeSchedulerOptions() const;

    mutable std::mutex mutex_;
    mutable RoutePlannerOptions options_;
    mutable Scheduler scheduler_;
    ScanHandlerAdapter scan_feed_;
    OdometryAdapter odometry_feed_;
    CommandAdapter command_feed_;
    mutable GraphPublisher graph_pub_;
    mutable BoundaryPublisher boundary_pub_;
    mutable std::shared_ptr<automsgs::msgs::geometry_msgs::Graph> graph_;
    mutable std::shared_ptr<automsgs::msgs::visualization_msgs::PolygonArray> polygons_;
    std::optional<perception::MapReadView> map_;
    std::optional<autonomy::navigation::Pose2d> scan_center_;
    std::optional<double> scan_center_z_;
    mutable bool ready_ = false;
    bool allow_unknown_ = false;
    mutable std::uint64_t observation_revision_ = 0;
    mutable PlannerMetrics metrics_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_ROUTE_PLANNER_HPP_
