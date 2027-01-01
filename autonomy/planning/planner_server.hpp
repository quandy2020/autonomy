/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_SERVER_HPP_
#define AUTONOMY_PLANNING_PLANNER_SERVER_HPP_

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "autolink/action/simple_action_server.hpp"
#include "autolink/autolink.hpp"
#include "autolink/service/service.hpp"
#include "autonomy/common/macros.hpp"
#include <automsgs/msgs/geometry_msgs/point.pb.h>
#include <automsgs/msgs/geometry_msgs/quaternion.pb.h>
#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/transform.pb.h>
#include <automsgs/msgs/geometry_msgs/transform_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/twist.pb.h>
#include <automsgs/msgs/geometry_msgs/twist_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/vector3.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/map_msgs/occupancy_grid.pb.h>
#include <automsgs/actions/nav_actions.pb.h>
#include <automsgs/srvs/is_path_valid.pb.h>
#include <automsgs/srvs/clear_entire_costmap.pb.h>
#include <automsgs/srvs/get_plan.pb.h>
#include "autonomy/map/costmap_2d/costmap_2d_wrapper.hpp"
#include "autonomy/planning/common/planner_interface.hpp"
#include "autonomy/planning/common/smoother_interface.hpp"
#include "autonomy/planning/proto/planning_options.pb.h"

namespace autonomy {
namespace map {
namespace costmap_2d {
class Costmap2D;
class Costmap2DWrapper;
}  // namespace costmap_2d
}  // namespace map
}  // namespace autonomy

namespace autonomy {
namespace planning {

namespace nav_proto = automsgs::actions;
namespace nav_srvs = automsgs::srvs;
namespace err_proto = automsgs::msgs::status_msgs;
namespace planner {
namespace far_planner {
class PlannerVisualizer;
}  // namespace far_planner
}  // namespace planner

/**
 * Global planner server aligned with nav2_planner.
 *
 * On construction: loads plugins, starts the global costmap, and registers
 * autolink action servers (compute_path_to_pose, compute_path_through_poses)
 * plus the is_path_valid service. On destruction: tears down endpoints and
 * stops the costmap.
 *
 * Requires autolink::Init() before construction when action/service endpoints
 * are needed.
 */
class PlannerServer
{
public:
    using PlannerMap =
        std::unordered_map<std::string, common::GlobalPlanner::SharedPtr>;

    using PathValidRequest = nav_srvs::IsPathValid_Request;
    using PathValidResponse = nav_srvs::IsPathValid_Response;
    using ClearCostmapRequest = nav_srvs::ClearEntireCostmap_Request;
    using ClearCostmapResponse = nav_srvs::ClearEntireCostmap_Response;
    using GetPlanRequest = nav_srvs::GetPlan_Request;
    using GetPlanResponse = nav_srvs::GetPlan_Response;
    using ComputePathToPoseServer =
        autolink::action::SimpleActionServer<nav_proto::ComputePathToPoseAction>;
    using ComputePathThroughPosesServer =
        autolink::action::SimpleActionServer<nav_proto::ComputePathThroughPosesAction>;
    using SmoothPathServer =
        autolink::action::SimpleActionServer<nav_proto::SmoothPathAction>;

    /** Counters updated by planning callbacks. */
    struct PlannerMetrics {
        std::atomic<uint64_t> plans_requested{0};
        std::atomic<uint64_t> plans_succeeded{0};
        std::atomic<uint64_t> plans_failed{0};
    };

    using PathUpdateCallback =
        std::function<void(const automsgs::msgs::nav_msgs::Path&)>;

    AUTONOMY_SMART_PTR_DEFINITIONS(PlannerServer)

    /**
     * @param options Planner, costmap, and plugin configuration.
     * @pre options must describe at least one loadable planner plugin.
     */
    explicit PlannerServer(const proto::PlannerOptions& options);
    ~PlannerServer();

    /** Shared global costmap used by all loaded planner plugins. */
    map::costmap_2d::Costmap2DWrapper::SharedPtr GetCostmapWrapper() const {
        return costmap_wrapper_;
    }

    /** Default plugin id from configuration (falls back when unset). */
    const std::string& GetDefaultPlannerId() const {
        return default_planner_id_;
    }

    /**
     * @brief Retrieve the configured plugin shared by navigation and exploration.
     * @param planner_id Instance id, or empty to select the configured default.
     * @return The existing configured instance; nullptr for an unknown id.
     * @details The registry is immutable after construction. Callers retain the
     *          same plugin and costmap lifetime, rather than creating a second
     *          visibility graph. Calls must not race server destruction.
     */
    common::GlobalPlanner::SharedPtr GetPlanner(
        const std::string& planner_id = "") const;

    /**
     * Registers a callback invoked after a successful plan (nav2 "plan" topic).
     * @param callback Receives each newly computed path; may be empty to disable.
     */
    void SetPathUpdateCallback(PathUpdateCallback callback);

    /**
     * Runs a single plugin planning request without action-server orchestration.
     *
     * @param start Start pose in any frame transformable to the costmap global frame.
     * @param goal Goal pose in any frame transformable to the costmap global frame.
     * @param planner_id Plugin id; empty selects the sole plugin when only one exists.
     * @param cancel_checker Called during planning; return true to abort.
     * @return Path in the costmap global frame.
     * @throws common::PlannerException on plugin failure or invalid id.
     * @pre Planner plugins are loaded and activated (true after construction).
     */
    automsgs::msgs::nav_msgs::Path GetPlan(
        const automsgs::msgs::geometry_msgs::PoseStamped& start,
        const automsgs::msgs::geometry_msgs::PoseStamped& goal,
        const std::string& planner_id, std::function<bool()> cancel_checker);

    /**
     * Checks whether the path ahead of the robot is collision-free on the costmap.
     *
     * @param path Path to validate in the costmap global frame.
     * @param max_cost Maximum traversable cost (253 matches nav2 default).
     * @param consider_unknown_as_obstacle Treat unknown cells as lethal when true.
     * @param strict_result When supplied, include near-field costs and report
     *        blocked segment endpoints in path order (first arrival only during motion).
     *        Missing localization fails.
     * @param check_from_start Check every pose of an unsent strict path.
     * @return false if the path is empty, costmap is unavailable, or a collision
     *         is found from the closest path index to the robot onward.
     */
    bool IsPathValid(const automsgs::msgs::nav_msgs::Path& path,
                     uint8_t max_cost = 253,
                     bool consider_unknown_as_obstacle = false,
                     PathValidResponse* strict_result = nullptr,
                     bool check_from_start = false) const;

    /** Clears transient layers on the global costmap (recovery / mapping). */
    void ClearEntireCostmap();

    /** @brief Serve exact graph queries without altering the navigation action.
     * @param request Existing automsgs service request with caller correlation.
     * @param[out] response Path and evidence copied from the same graph snapshot.
     * @details Unsupported plugins fail when graph evidence is required. Failures
     * retain correlation and clear the path; checked NO_ROUTE retains source
     * evidence. No LastRoute cache is consulted.
     */
    void QueryRoute(const GetPlanRequest& request, GetPlanResponse& response);

private:
    /** @brief Publish the current immutable FAR graph and route to Autoviz. */
    void PublishFarGraph(const std::string& planner_id);

    void RegisterAutolinkEndpoints();
    void ComputePlan();
    void ComputePlanThroughPoses();
    void SmoothPathAction();

    void LoadPlannerPlugins();
    void WaitForCostmap();

    bool TransformPosesToGlobalFrame(
        automsgs::msgs::geometry_msgs::PoseStamped& curr_start,
        automsgs::msgs::geometry_msgs::PoseStamped& curr_goal);

    bool ValidatePath(const automsgs::msgs::geometry_msgs::PoseStamped& curr_goal,
                      const automsgs::msgs::nav_msgs::Path& path,
                      const std::string& planner_id);

    void PublishPlan(const automsgs::msgs::nav_msgs::Path& path,
                     const std::string& request_id = "");
    void PublishCorrelatedPlan(const automsgs::msgs::nav_msgs::Path& path,
                               const std::string& request_id);

    proto::PlannerOptions options_;
    PlannerMap planners_;
    std::vector<std::string> planner_ids_;
    double max_planner_duration_{0.0};
    std::string planner_ids_concat_;
    std::string default_planner_id_;
    bool plugins_loaded_{false};

    map::costmap_2d::Costmap2DWrapper::SharedPtr costmap_wrapper_{nullptr};
    map::costmap_2d::Costmap2D* costmap_{nullptr};
    std::mutex dynamic_params_mutex_;
    PathUpdateCallback path_update_callback_;
    PlannerMetrics metrics_;

    std::shared_ptr<autolink::Node> node_;
    std::shared_ptr<ComputePathToPoseServer> compute_path_to_pose_server_;
    std::shared_ptr<ComputePathThroughPosesServer>
        compute_path_through_poses_server_;
    std::shared_ptr<SmoothPathServer> smooth_path_server_;
    std::shared_ptr<autolink::Service<PathValidRequest, PathValidResponse>>
        path_valid_service_;
    std::shared_ptr<autolink::Service<ClearCostmapRequest, ClearCostmapResponse>>
        clear_costmap_service_;
    std::shared_ptr<autolink::Service<GetPlanRequest, GetPlanResponse>>
        get_plan_service_;  ///< Graph query worker, retired before plugin destruction.
    std::shared_ptr<autolink::Reader<automsgs::msgs::map_msgs::OccupancyGrid>>
        map_reader_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::nav_msgs::Path>>
        plan_writer_;
    std::shared_ptr<autolink::Writer<nav_proto::CorrelatedPlan>> correlated_plan_writer_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::map_msgs::OccupancyGrid>>
        costmap_writer_;
    std::shared_ptr<planner::far_planner::PlannerVisualizer>
        far_graph_visualizer_;

    std::shared_ptr<common::Smoother> default_smoother_;
    std::string default_smoother_id_;
};

}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_SERVER_HPP_
