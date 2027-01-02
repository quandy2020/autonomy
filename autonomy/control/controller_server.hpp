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

#pragma once

#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>


#include "autolink/autolink.hpp"
#include "autolink/node/reader.hpp"
#include "autolink/node/writer.hpp"
#include "autonomy/control/constants.hpp"
#include "autonomy/common/macros.hpp"
#include <automsgs/msgs/builtin_interfaces/time.pb.h>
#include <automsgs/msgs/builtin_interfaces/duration.pb.h>
#include <automsgs/msgs/time_utils.hpp>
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
#include <automsgs/msgs/map_msgs/grid_map.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>
#include <automsgs/msgs/sensor_msgs/laser_scan.pb.h>
#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <automsgs/msgs/sensor_msgs/imu.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud.pb.h>
#include <automsgs/msgs/diagnostic_msgs/diagnostic_array.pb.h>
#include <automsgs/msgs/std_msgs/float32_multi_array.pb.h>
#include <automsgs/msgs/std_msgs/string.pb.h>
#include "autonomy/control/common/controller_interface.hpp"
#include "autonomy/control/common/goal_checker_interface.hpp"
#include "autonomy/control/common/progress_checker_interface.hpp"
#include "autonomy/control/proto/controller_options.pb.h"
#include "autonomy/control/utils/odometry_utils.hpp"
#include "autonomy/control/controller/mppi_controller/tools/grid_map_buffer.hpp"
#include "autonomy/map/costmap_2d/costmap_2d_wrapper.hpp"
#include "autonomy/map/costmap_2d/utils/robot_utils.hpp"
#include "autonomy/transform/buffer.hpp"

namespace autonomy {
namespace control {

/** @brief Actual platform state and command transport for an embedded native controller.
 * Callbacks are bounded and thread safe. read_odometry returns healthy calibrated
 * acquisition feedback in the supplied shared map frame. publish_command owns
 * independent command admission and transport; accepting a write is not a
 * physical-stop receipt. No global odom/map or command channel is used in this mode.
 */
struct NativeControllerIO {
    std::function<std::optional<automsgs::msgs::nav_msgs::Odometry>()> read_odometry;  ///< Actual calibrated state, absent when its owner is unhealthy.
    std::function<bool(const automsgs::msgs::geometry_msgs::TwistStamped&)> publish_command;  ///< Actual safety/transport operation; failure cannot fall back to global cmd_vel.
    double maximum_state_age = .25;  ///< Maximum original acquisition age in system-epoch seconds.
};

/** @brief Optional caps scoped to one FollowPath goal, including preemption. */
struct FollowPathLimits {
    std::optional<double> linear_speed;  ///< Planar speed magnitude [m/s].
    std::optional<double> angular_speed;  ///< Absolute yaw rate [rad/s].
    std::optional<double> lateral_accel;  ///< Speed times absolute yaw rate [m/s²].

    std::optional<double> linear_accel;  ///< Maximum speed increase [m/s²].
    std::optional<double> angular_accel;  ///< Maximum yaw-rate increase [rad/s²].

    /// Every supplied magnitude must be finite and strictly positive.
    bool Valid() const;

    /**
     * @brief Scale planar twist components together to preserve turning radius.
     * @param[in,out] command Controller proposal before publication.
     * @param[in] previous Last published command, zero after a stop.
     * @param[in] period_seconds Nominal controller period in seconds.
     * @throws common::ControllerException If a bounded proposal is invalid.
     * @note Reductions and stops are never delayed by the increase limits.
     */
    void Apply(automsgs::msgs::geometry_msgs::TwistStamped& command,
               const automsgs::msgs::geometry_msgs::TwistStamped& previous,
               double period_seconds) const;
};

class ControllerServer
{
public:
    using ControllerMap =
        std::unordered_map<std::string, common::ControllerInterface::SharedPtr>;
    using GoalCheckerMap =
        std::unordered_map<std::string, common::GoalChecker::SharedPtr>;
    using ProgressCheckerMap =
        std::unordered_map<std::string, common::ProgressChecker::SharedPtr>;

    /**
     * Define ControllerServer::SharedPtr type
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(ControllerServer)

    /**
     * @brief A constructor for nautonomy::control::ControllerServer
     * @param options Additional options to control creation of the node.
     */
    ControllerServer(const proto::ControllerOptions& options);
    /** @brief Embed existing controller/checker plugins on an actual shared map and native platform IO.
     * @details The map is retained before plugin configuration. Callback absence
     * or malformed age policy throws; native input never falls back to global TF
     * or unverified zero-filled velocity. The requested plugins remain unchanged.
     */
    ControllerServer(const proto::ControllerOptions& options,
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap, NativeControllerIO io);

    /**
     * @brief Destrructor for ControllerServer
     */
    ~ControllerServer();

    /// @brief Optional ceiling in m/s. An absent result requests a full stop.
    using BehaviorLimit = std::function<std::optional<double>(
        const automsgs::msgs::nav_msgs::Path&,
        const automsgs::msgs::geometry_msgs::PoseStamped&,
        const automsgs::msgs::geometry_msgs::TwistStamped&)>;
    /// @brief Install before Start. An empty callback preserves plugin control.
    void SetBehaviorLimit(BehaviorLimit limit);

    /// @brief Optional local reference path provider (e.g. Navigation::ReferencePath).
    using BehaviorPath = std::function<bool(automsgs::msgs::nav_msgs::Path&)>;
    /// @brief Install before Start to forward behavior bypass/SSC trajectories
    ///        to the active controller plugin before ComputeVelocityCommands.
    void SetBehaviorPath(BehaviorPath provider);

    void Start();
    void Shutdown();

    bool AttachAutolinkNode(std::shared_ptr<autolink::Node> node);
    void DetachAutolinkNode();

    void SetSharedCostmap(
        std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap);

    void UpdateOdometry(const automsgs::msgs::nav_msgs::Odometry& odom);
    bool GetLatestOdometry(automsgs::msgs::nav_msgs::Odometry& odom) const;

    /** Load controller / checker plugins from options (idempotent). */
    void LoadPlugins();

    /** Forward LaserScan to controllers that consume scan observations. */
    void PublishLaserScanToControllers(
        const automsgs::msgs::sensor_msgs::LaserScan& laser_scan);
    /** Forward Image to policy_controller instances. */
    void PublishImageToControllers(
        const automsgs::msgs::sensor_msgs::Image& image);
    /** Forward PointCloud2 to policy_controller instances. */
    void PublishPointCloudToControllers(
        const automsgs::msgs::sensor_msgs::PointCloud2& point_cloud);
    void PublishJointStateToControllers(
        const automsgs::msgs::sensor_msgs::JointState& joint_state);
    void PublishImuToControllers(const automsgs::msgs::sensor_msgs::Imu& imu);
    void PublishCommandToControllers(
        const automsgs::msgs::geometry_msgs::TwistStamped& command);
    void PublishLidarBevToControllers(
        const automsgs::msgs::std_msgs::Float32MultiArray& array);
    void PublishRawTensorToControllers(
        const automsgs::msgs::std_msgs::Float32MultiArray& array);
    void PublishPolicyDiagnostics();
    void ReloadPolicyConfig(const std::string& config_path);

    bool GetRobotPose(automsgs::msgs::geometry_msgs::PoseStamped& pose);
    /** @brief Actual configured body frame used by existing tracking and recovery commands. */
    const std::string& GetRobotBaseFrame() const { return robot_base_frame_; }
    void PublishVelocity(const automsgs::msgs::geometry_msgs::TwistStamped& cmd_vel);
    void PublishZeroVelocity();

protected:

    /**
     * @brief FollowPath action server callback. Handles action server updates
     * and spins server until goal is reached
     *
     * Provides global path to controller received from action client. Twist
     * velocities for the robot are calculated and published using controller at
     * the specified rate till the goal is reached.
     * @throw nav2_core::PlannerException
     */
    void ComputeControl(bool reset_plugins = true);

    /**
     * @brief Find the valid controller ID name for the given request
     *
     * @param c_name The requested controller name
     * @param name Reference to the name to use for control if any valid
     * available
     * @return bool Whether it found a valid controller to use
     */
    bool FindControllerId(const std::string& c_name, std::string& name);

    /**
     * @brief Find the valid goal checker ID name for the specified parameter
     *
     * @param c_name The goal checker name
     * @param name Reference to the name to use for goal checking if any valid
     * available
     * @return bool Whether it found a valid goal checker to use
     */
    bool FindGoalCheckerId(const std::string& c_name, std::string& name);

    /**
     * @brief Find the valid progress checker ID name for the specified
     * parameter
     *
     * @param c_name The progress checker name
     * @param name Reference to the name to use for progress checking if any
     * valid available
     * @return bool Whether it found a valid progress checker to use
     */
    bool FindProgressCheckerId(const std::string& c_name, std::string& name);

    /**
     * @brief Calculates velocity and publishes to "cmd_vel" topic
     */
    void ComputeAndPublishVelocity(const FollowPathLimits& limits, double period_seconds);

    /**
     * @brief Calls setPlannerPath method with an updated path received from
     * action server
     */
    void UpdateGlobalPath();

    /**
     * @brief Called on goal exit.
     * @param clear_visual_plan When false (FollowPath preempt), keep /plan
     *        so Autoviz does not flash an empty overlay between paths.
     */
    void OnGoalExit(bool clear_visual_plan = true);

    /**
     * @brief Checks if goal is reached
     * @return true or false
     */
    bool IsGoalReached();

    common::ControllerInterface* GetActiveController();
    common::GoalChecker* GetActiveGoalChecker();
    common::ProgressChecker* GetActiveProgressChecker();

    // The controller needs a costmap node
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap_wrapper_;
    std::shared_ptr<transform::Buffer> tf_buffer_;
    std::string global_frame_{"map"};
    std::string robot_base_frame_{"base_link"};
    double goal_reached_tolerance_{0.25};
    std::unique_ptr<std::thread> costmap_thread_{nullptr};

    // Odom Smoother
    std::shared_ptr<utils::OdomSmoother> odom_smoother_;


    // Progress Checker Plugin
    ProgressCheckerMap progress_checkers_;
    std::vector<std::string> default_progress_checker_ids_;
    std::vector<std::string> default_progress_checker_types_;
    std::vector<std::string> progress_checker_ids_;
    std::vector<std::string> progress_checker_types_;
    std::string progress_checker_ids_concat_, current_progress_checker_;

    // Goal Checker Plugin
    GoalCheckerMap goal_checkers_;
    std::vector<std::string> default_goal_checker_ids_;
    std::vector<std::string> default_goal_checker_types_;
    std::vector<std::string> goal_checker_ids_;
    std::vector<std::string> goal_checker_types_;
    std::string goal_checker_ids_concat_, current_goal_checker_;

    // Controller Plugins
    ControllerMap controllers_;
    std::vector<std::string> default_ids_;
    std::vector<std::string> default_types_;
    std::vector<std::string> controller_ids_;
    std::vector<std::string> controller_types_;
    std::string controller_ids_concat_, current_controller_;

    double controller_frequency_;
    double min_x_velocity_threshold_;
    double min_y_velocity_threshold_;
    double min_theta_velocity_threshold_;

    double failure_tolerance_;
    bool use_realtime_priority_;
    bool publish_zero_velocity_;
    automsgs::msgs::builtin_interfaces::Duration costmap_update_timeout_;

    // Whether we've published the single controller warning yet
    automsgs::msgs::geometry_msgs::PoseStamped end_pose_;

    // Last time the controller generated a valid command
    automsgs::msgs::builtin_interfaces::Time last_valid_cmd_time_;

    // Current path container
    automsgs::msgs::nav_msgs::Path current_path_;
    automsgs::msgs::geometry_msgs::TwistStamped last_cmd_vel_{};

    std::string follow_controller_id_;
    std::string follow_goal_checker_id_;
    std::string follow_progress_checker_id_;

    std::shared_ptr<autolink::Writer<automsgs::msgs::geometry_msgs::TwistStamped>>
        cmd_vel_writer_;
    /** Clears latched Autoviz GlobalPlan overlays when FollowPath exits. */
    std::shared_ptr<autolink::Writer<automsgs::msgs::nav_msgs::Path>>
        plan_clear_writer_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::map_msgs::OccupancyGrid>>
        costmap_writer_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::nav_msgs::Odometry>>
        odom_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::sensor_msgs::LaserScan>>
        scan_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::sensor_msgs::Image>>
        image_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::sensor_msgs::PointCloud2>>
        point_cloud_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::sensor_msgs::JointState>>
        joint_state_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::sensor_msgs::Imu>>
        imu_reader_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::sensor_msgs::JointState>>
        joint_command_writer_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::std_msgs::Float32MultiArray>>
        lidar_bev_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::std_msgs::Float32MultiArray>>
        raw_tensor_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::std_msgs::String>>
        policy_reload_reader_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::diagnostic_msgs::DiagnosticArray>>
        policy_diagnostics_writer_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::map_msgs::OccupancyGrid>>
        map_reader_;
    std::shared_ptr<autolink::Reader<automsgs::msgs::map_msgs::GridMap>>
        follow_grid_reader_;
    std::shared_ptr<controller::mppi_controller::tools::GridMapBuffer>
        follow_grid_buffer_;

    bool follow_path_active_{false};
    bool follow_path_is_closed_{false};
    bool follow_has_last_travel_pose_{false};
    double follow_path_length_{0.0};
    double follow_distance_traveled_{0.0};
    double follow_min_distance_before_goal_{0.0};
    automsgs::msgs::geometry_msgs::PoseStamped follow_last_travel_pose_;
    bool plugins_loaded_{false};
    bool controllers_active_{false};
    float transform_tolerance_{0.1f};

    // Dynamic parameters lock
    std::mutex dynamic_params_lock_;

private:
    BehaviorLimit behavior_limit_;
    BehaviorPath behavior_path_;
    proto::ControllerOptions options_;
    std::optional<NativeControllerIO> native_io_;  ///< Immutable native state/command bindings, empty for ordinary applications.
    /** @brief Read and validate actual same-frame acquisition feedback without global-source fallback. */
    bool ReadNativeOdometry(automsgs::msgs::nav_msgs::Odometry& odometry) const;

    struct AutolinkActionServers;
    AutolinkActionServers* autolink_actions_{nullptr};
    std::shared_ptr<autolink::Node> node_;
};

}  // namespace control
}  // namespace autonomy
