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
 * @file scheduler.hpp
 * @brief FAR algorithm scheduler: perception, contour, graph, and search.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCHEDULER_SCHEDULER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCHEDULER_SCHEDULER_HPP_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/planning/planner/far_planner/common/cloud_operations.hpp"
#include "autonomy/planning/planner/far_planner/common/geometry.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/common/surface_direction.hpp"
#include "autonomy/planning/planner/far_planner/contour/contour_detector.hpp"
#include "autonomy/planning/planner/far_planner/contour/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/graph/dynamic_graph.hpp"
#include "autonomy/planning/planner/far_planner/graph/graph_messenger.hpp"
#include "autonomy/planning/planner/far_planner/graph/static_snapshot.hpp"
#include "autonomy/planning/planner/far_planner/scheduler/scheduler_options.hpp"
#include "autonomy/planning/planner/far_planner/perception/map_handler.hpp"
#include "autonomy/planning/planner/far_planner/perception/scan_handler.hpp"
#include "autonomy/planning/planner/far_planner/planning/graph_planner.hpp"
#include "autonomy/planning/planner/far_planner/visualizer/dp_visualizer.hpp"
#include "autonomy/transform/buffer.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::Scheduler
 * @brief Runs one FAR cycle: ingest clouds, update the visibility graph, plan.
 *
 * Each instance owns a PlannerContext and a StaticSnapshot. EnterRuntime()
 * swaps process-wide statics so several Scheduler objects can coexist.
 * Public methods that touch those statics must run inside RuntimeGuard.
 */
class Scheduler {
public:
    /**
     * @brief Construct an idle scheduler; call Initialize() before ingesting data.
     */
    Scheduler();

    /**
     * @brief Release this scheduler's claim on process-wide FAR statics.
     */
    ~Scheduler();

    /**
     * @brief Load parameters and initialize every FAR module.
     * @param[in] params Yaml-aligned scheduler parameters.
     */
    void Initialize(const SchedulerOptions& params);

    /**
     * @brief Clear the graph, map clouds, contours, and planner state.
     */
    void ResetEnvironmentAndGraph();

    /**
     * @brief Ingest a robot pose, transforming into the world frame when needed.
     *
     * @param[in] robot_position Robot position in @p frame_id.
     * @param[in] heading Planar heading in @p frame_id.
     * @param[in] frame_id Source frame; empty or world frame skips TF.
     */
    void IngestOdom(const Point3D& robot_position, const Point3D& heading,
                    const std::string& frame_id = {});

    /**
     * @brief Ingest a surrounding terrain cloud and update map grids.
     * @param[in] cloud Terrain cloud with FAR intensity encoding.
     * @param[in] frame_id Source frame of @p cloud.
     */
    void IngestTerrainCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                            const std::string& frame_id = {});

    /**
     * @brief Ingest a local terrain cloud used by TerrainPlanner.
     * @param[in] cloud Local terrain cloud.
     * @param[in] frame_id Source frame of @p cloud.
     */
    void IngestLocalTerrainCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                 const std::string& frame_id = {});

    /**
     * @brief Ingest a scan cloud used to extract dynamic obstacles.
     * @param[in] cloud Current scan cloud.
     * @param[in] frame_id Source frame of @p cloud.
     */
    void IngestScanCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                         const std::string& frame_id = {});

    /**
     * @brief Install a new planning goal in the world frame.
     * @param[in] goal Goal position in @p frame_id.
     * @param[in] frame_id Source frame of @p goal.
     */
    void SetGoal(const Point3D& goal, const std::string& frame_id = {});

    /**
     * @brief Extract contours, update the visibility graph, and refresh debug markers.
     */
    void UpdateGraph();

    /**
     * @brief Search a path from the robot vertex to the current goal.
     *
     * @param[out] global_path Vertex path, empty on failure.
     * @param[out] is_reach_goal True when the robot has reached the goal.
     * @param[out] is_free_nav True when the path is a free-nav path.
     * @param[out] is_planning_fails True when GraphPlanner failed.
     * @param[out] current_free_goal Goal position after free-space adjustment.
     * @return true when a non-empty path is available.
     */
    bool Plan(std::vector<NavigationNode::SharedPtr>& global_path, bool& is_reach_goal,
              bool& is_free_nav, bool& is_planning_fails, Point3D& current_free_goal);

    /** @return true after the first non-empty visibility graph. */
    bool GraphReady() const { return is_graph_initialized_; }

    /** @return Current visibility-graph vertices. */
    const std::vector<NavigationNode::SharedPtr>& navigation_graph() const {
        return navigation_graph_;
    }

    /** @return Mutable GraphPlanner owned by this scheduler. */
    GraphPlanner& graph_planner() { return graph_planner_; }
    /** @return GraphPlanner owned by this scheduler. */
    const GraphPlanner& graph_planner() const { return graph_planner_; }

    /** @return Mutable DynamicGraph owned by this scheduler. */
    DynamicGraph& dynamic_graph() { return dynamic_graph_; }

    /** @return Mutable ScanHandler owned by this scheduler. */
    ScanHandler& scan_handler() { return scan_handler_; }

    /** @return Mutable GraphMessenger owned by this scheduler. */
    GraphMessenger& graph_messenger() { return graph_messenger_; }

    /** @return Parameters last passed to Initialize(). */
    const SchedulerOptions& params() const { return scheduler_options_; }

    /**
     * @brief Replace the world frame used by TF, graph encoding, and markers.
     * @param[in] world_frame Nonempty frame id; empty values are ignored.
     */
    void SetWorldFrame(const std::string& world_frame);

    /** @return Robot position in the world frame. */
    Point3D RobotPosition() const { return robot_position_; }

    /** @return Robot heading in the world frame. */
    Point3D RobotHeading() const { return robot_heading_; }

    /** @return true when the last plan reused a momentum path. */
    bool UsedLastMomentum() const { return graph_planner_.UsedLastMomentum(); }

    /** @brief Request a graph reset on the next UpdateGraph() call. */
    void RequestReset() { is_reset_environment_ = true; }

    /**
     * @brief Pause or resume graph updates.
     * @param[in] stop True to freeze vertex extraction.
     */
    void SetStopUpdate(bool stop) { is_stop_update_ = stop; }

    /**
     * @brief Forward an attemptable command to GraphPlanner.
     * @param[in] attemptable True to leave free-nav.
     */
    void SetAttemptable(bool attemptable) { graph_planner_.SetAttemptable(attemptable); }

    /**
     * @brief Merge a decoded visibility graph into the live graph.
     * @param[in] graph Encoded graph from GraphMessenger.
     */
    void ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph);

    /** @return Last graph encoded by GraphMessenger. */
    const automsgs::msgs::geometry_msgs::Graph& LastEncodedGraph() const {
        return graph_messenger_.LastEncodedGraph();
    }

    /** @return Local boundary segments kept for the current cycle. */
    const std::vector<std::pair<Point3D, Point3D>>& LocalBoundary() const {
        return local_boundary_;
    }

private:
    friend class RuntimeGuard;

    /**
     * @brief Bind this scheduler's context and restore its static snapshot.
     */
    void EnterRuntime() const;

    /**
     * @brief Drop one nested runtime level and unlock the process mutex.
     */
    void LeaveRuntime() const;

    /**
     * @brief Copy scheduler parameters into PlannerContext and module params.
     */
    void LoadParameters();

    /**
     * @brief Keep local boundary segments inside the local planner range.
     * @param[in] local_boundary ContourGraph local boundary of this cycle.
     */
    void HandleLocalBoundary(const std::vector<std::pair<Point3D, Point3D>>& local_boundary);

    /**
     * @brief Filter, finite-check, and transform a cloud into the world frame.
     *
     * @param[in] input_cloud Source cloud.
     * @param[out] output_cloud Filtered world-frame cloud.
     * @param[in] frame_id Source frame of @p input_cloud.
     */
    void ProcessCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                      const pcl::PointCloud<pcl::PointXYZI>::Ptr& output_cloud,
                      const std::string& frame_id);

    /** @return Shared TF buffer, or null when TF is unavailable. */
    std::shared_ptr<autonomy::transform::Buffer> TfBuffer() const;

    /**
     * @brief Extend a convex waypoint along the free surface until obstacles appear.
     *
     * @param[in] navigation_node Waypoint being projected.
     * @param[in] obstacle_cloud Surrounding obstacle cloud.
     * @param[in,out] free_distance Remaining free distance along the extension.
     * @return Extended viewpoint, or the original node position.
     */
    Point3D ExtendViewpointOnObstacleCloud(const NavigationNode::SharedPtr& navigation_node,
                                           const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
                                           float& free_distance);

    /**
     * @brief Project the next waypoint with heading momentum and free distance.
     *
     * @param[in] navigation_node Next graph waypoint.
     * @param[in] last_navigation_node Previous waypoint, or null.
     * @return Projected waypoint in the world frame.
     */
    Point3D ProjectNavigationWaypoint(const NavigationNode::SharedPtr& navigation_node,
                                     const NavigationNode::SharedPtr& last_navigation_node);

    /**
     * @brief Extract dynamic obstacles from the current scan and map clouds.
     *
     * @param[in] scan_cloud Current scan.
     * @param[in] obstacle_cloud Surrounding obstacles.
     * @param[in] free_cloud Surrounding free space.
     * @param[out] dynamic_obstacle_cloud Extracted dynamic obstacles.
     */
    void ExtractDynamicObstaclesFromScan(
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& scan_cloud,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud,
        const pcl::PointCloud<pcl::PointXYZI>::Ptr& dynamic_obstacle_cloud);

    /** @return true when both a terrain cloud and odometry have arrived. */
    bool HasRequiredInputs() const { return is_cloud_initialized_ && is_odometry_initialized_; }

    /** @brief Clear per-cycle vertex and contour buffers. */
    void ClearTemporaryMemory() {
        new_vertices_->clear();
        new_nodes_.clear();
        navigation_graph_.clear();
        clear_nodes_.clear();
        new_contour_nodes_.clear();
        near_navigation_graph_.clear();
        realworld_contour_.clear();
    }

    /** @brief Reset odometry, planner, and graph flags after an environment reset. */
    void ResetInternalValues() {
        odometry_node_ = nullptr;
        is_planner_running_ = false;
        is_graph_initialized_ = false;
        ClearTemporaryMemory();
    }

    Point3D robot_position_;
    Point3D robot_heading_;
    Point3D navigation_heading_;

    bool is_reset_environment_ = false;
    bool is_stop_update_ = false;
    bool is_initialized_ = false;
    bool is_cloud_initialized_ = false;
    bool is_scan_initialized_ = false;
    bool is_odometry_initialized_ = false;
    bool is_planner_running_ = false;
    bool is_graph_initialized_ = false;

    pcl::PointCloud<pcl::PointXYZI>::Ptr new_vertices_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr temporary_obstacle_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr temporary_free_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr temporary_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr scan_grid_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr local_terrain_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr terrain_height_cloud_;
    pcl::PointCloud<pcl::PointXYZI>::Ptr viewpoint_around_cloud_;
    pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr viewpoint_obstacle_tree_;

    NavigationNode::SharedPtr odometry_node_;
    NavigationNode::SharedPtr navigation_node_;
    std::vector<NavigationNode::SharedPtr> new_nodes_;
    std::vector<NavigationNode::SharedPtr> navigation_graph_;
    std::vector<NavigationNode::SharedPtr> near_navigation_graph_;
    std::vector<NavigationNode::SharedPtr> clear_nodes_;

    std::vector<ContourNode::SharedPtr> new_contour_nodes_;
    std::vector<std::vector<Point3D>> realworld_contour_;
    std::vector<std::pair<Point3D, Point3D>> local_boundary_;

    ContourDetector contour_detector_;
    DynamicGraph dynamic_graph_;
    DPVisualizer visualizer_;
    GraphPlanner graph_planner_;
    ContourGraph contour_graph_;
    MapHandler map_handler_;
    ScanHandler scan_handler_;
    GraphMessenger graph_messenger_;

    mutable PlannerContext context_;
    mutable StaticSnapshot runtime_;
    mutable int runtime_depth_ = 0;

    SchedulerOptions scheduler_options_;
    ContourDetectParams contour_detect_params_;
    ParameterHandler graph_params_;
    GraphPlannerParams graph_planner_params_;
    MapHandlerParams map_params_;
    ScanHandlerParams scan_params_;
};

/**
 * @class autonomy::planning::planner::far_planner::RuntimeGuard
 * @brief Binds PlannerContext and process-wide FAR statics to one scheduler.
 *
 * Construction enters the runtime. Destruction leaves it. Nested guards on
 * the same scheduler only adjust the depth counter. The guard is neither
 * copyable nor movable.
 */
class RuntimeGuard {
public:
    /**
     * @brief Enter @p scheduler runtime for the lifetime of this guard.
     * @param[in] scheduler Scheduler whose context and statics become active.
     */
    explicit RuntimeGuard(const Scheduler& scheduler) : scheduler_(scheduler) {
        scheduler_.EnterRuntime();
    }

    /**
     * @brief Leave the runtime entered by the constructor.
     */
    ~RuntimeGuard() { scheduler_.LeaveRuntime(); }

    RuntimeGuard(const RuntimeGuard&) = delete;
    RuntimeGuard& operator=(const RuntimeGuard&) = delete;

private:
    const Scheduler& scheduler_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_SCHEDULER_SCHEDULER_HPP_
