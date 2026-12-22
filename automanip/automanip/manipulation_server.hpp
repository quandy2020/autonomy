/*
 * Copyright 2026 The Openbot Authors
 *
 * Runtime server (MoveIt move_group analogue) — capability container.
 */

#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "autolink/node/node.hpp"
#include "autolink/node/writer.hpp"
#include "autonomy/common/macros.hpp"
#include "automanip/motion/execution/joint_trajectory_controller.hpp"
#include "automanip/motion/execution/effort_tracking_controller.hpp"
#include "automanip/motion/execution/joint_state_subscriber.hpp"
#include "automanip/motion/execution/loopback_joint_driver.hpp"
#include "automanip/motion/execution/trajectory_execution_manager.hpp"
#include "automanip/model/simple_robot_model.hpp"
#include "automanip/model/simple_robot_state.hpp"
#include "automanip/motion/dynamics/dynamics_solver_factory.hpp"
#include "automanip/common/kinematics_interface.hpp"
#include "automanip/pipeline/planning_pipeline.hpp"
#include "automanip/pipeline/task_planner.hpp"
#include "automanip/pipeline/pick_place.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/proto/manipulation_options.pb.h"
#include "automanip/motion/scene/occupancy_map_monitor.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/motion/scene/scene_monitor.hpp"
#include "automanip/dispatch/capability/capability.hpp"
#include "automanip/manipulation_options.hpp"
#include "automanip/model/manipulation_metrics.hpp"
#include "automanip/motion/servo/cartesian_servo.hpp"

#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/std_msgs/bool.pb.h>
#include <automsgs/msgs/std_msgs/float64_multi_array.pb.h>
#include <automsgs/msgs/std_msgs/int32.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

namespace automanip {

namespace dispatch {
class ManipulationActionServer;
class Capability;
}  // namespace dispatch

/**
 * @brief Runtime manipulation server (MoveIt move_group analogue).
 *
 * Owns model, scene, kinematics, planning pipeline, execution manager,
 * action server, and capability plugins.
 */
class ManipulationServer {
 public:
  /**
   * @brief Define ManipulationServer::SharedPtr type
   */
  AUTONOMY_SMART_PTR_DEFINITIONS(ManipulationServer)

  /** @brief Construct an uninitialized server. */
  ManipulationServer();

  /** @brief Stop the server and release owned resources. */
  ~ManipulationServer();

  /**
   * @brief Load options, resolve URDF, and construct plugins / subsystems.
   * @param[in] options Proto config (defaults may be loaded from conf files).
   * @return true on successful initialization.
   */
  bool Init(const ManipulationOptions& options = {});

  /**
   * @brief Start Autolink node, scene monitor, action server, and servo.
   * @return true if the server is running.
   */
  bool Start();

  /** @brief Stop subsystems and clear the running flag. */
  void Stop();

  /**
   * @brief Run the planning pipeline for @p request.
   * @param[in] request Motion plan request (group, goals, planner id, …).
   * @return Planner response with trajectory and error code.
   */
  ::automanip::proto::MotionPlanResponse Plan(
      const planner::MotionPlanRequest& request);

  /** @brief Run up to four independent pipelines on one frozen scene.
   * By default select the fastest trajectory, then shortest joint travel.
   * first_success requests cooperative cancellation after one valid result.
   */
  planner::TaskPlan PlanBest(const planner::MotionPlanRequest& request,
                             const std::vector<std::string>& planner_ids,
                             double timeout_seconds,
                             const std::function<bool()>& interrupted = {},
                             bool first_success = false);

  /** @brief Plan connected stages without executing or changing the live scene. */
  planner::TaskPlan PlanTask(const std::vector<planner::TaskStage>& stages,
                             double timeout_seconds,
                             const std::function<bool()>& interrupted = {});

  /** @brief Plan approach, grasp, lift, transfer, lower and retreat on one
   * scene. */
  planner::TaskPlan PlanPickPlace(
      const planner::PickPlaceRequest& request, double timeout_seconds,
      const std::function<bool()>& interrupted = {});

  // Called with the expected holding state and post-goal joint feedback.
  // Return promptly and only report true if independent gripper feedback
  // confirms the requested state. False aborts before any subsequent stroke.
  using ConfirmGrasp =
      std::function<bool(bool, const automsgs::msgs::sensor_msgs::JointState&)>;

  /** @brief Explicit hardware operation. Plans first, then executes all nine
   * stages without replacement. Each controller goal uses its configured
   * timeout.
   */
  ErrorCode PlanAndExecutePickPlace(
      const planner::PickPlaceRequest& request, double planning_timeout_seconds,
      const ConfirmGrasp& confirm,
      const std::function<bool()>& interrupted = {});

  /**
   * @brief Execute a trajectory via TrajectoryExecutionManager.
   * @param[in] trajectory Joint-space waypoints to follow.
   * @param[in] replace If true, preempt an in-flight goal; otherwise fail if busy.
   * @param[in] interrupted Optional action cancel or preemption check.
   * @return Error code from the execution manager.
   */
  ErrorCode ExecuteTrajectory(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
      bool replace = false, const std::function<bool()>& interrupted = {},
      std::uint32_t retries = 0,
      const execution::TrajectoryExecutionManager::Replan& replan = {});

  /** @brief Execute with request effort settings and payload inertias.
   * Reacquires the live scene and server dynamics for every attempt.
   * Execution never retimes a submitted trajectory.
   */
  ErrorCode ExecuteTrajectory(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
      const planner::MotionPlanRequest& request, bool replace = false,
      const std::function<bool()>& interrupted = {}, std::uint32_t retries = 0,
      const execution::TrajectoryExecutionManager::Replan& replan = {});

  /**
   * @brief Execute a trajectory; returns success as bool.
   * @param[in] trajectory Joint-space waypoints to follow.
   * @param[in] replace If true, preempt an in-flight goal; otherwise fail if busy.
   * @return true if execution completed with ErrorCode::SUCCESS.
   */
  bool Execute(const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory, bool replace = false);

  /** @brief Cancel in-flight trajectory execution. */
  void CancelExecution();

  /** @brief True when Execute is idle after cancel (not a certified e-stop). */
  bool WaitUntilMotionStopped(std::chrono::milliseconds timeout);

  /**
   * @brief Hardware (or loopback) joint feedback is complete and younger than
   * 250 ms. Offline logging controllers are always ready.
   */
  bool IsHardwareReady() const;

  /** @brief Empty when ready; otherwise a short reason. */
  std::string HardwareReadinessError() const;

  struct OperatorStatus {
    bool ready = false;
    bool executing = false;
    bool loopback = false;
    bool motion_stopped = true;
    std::string detail;
    std::string group;
    std::string planner_id;
    std::string pipeline_id;
    std::vector<std::string> named_states;
    std::vector<std::string> object_ids;
    std::vector<std::string> pipelines;
    automsgs::msgs::sensor_msgs::JointState joints;
    double last_plan_duration_seconds = 0;
  };

  OperatorStatus GetOperatorStatus() const;

  /** @brief Default planning pipeline, or nullptr if not initialized. */
  planner::PlanningPipeline* pipeline();

  /** @brief Named pipeline, or the default when @p id is empty. */
  planner::PlanningPipeline* pipeline(const std::string& id);

  /** @brief Registered pipeline ids, default first. */
  std::vector<std::string> PipelineIds() const;

  /** @brief Planning scene, or nullptr if not initialized. */
  scene::PlanningScene* scene();

  /** @brief Robot model, or nullptr if not initialized. */
  model::SimpleRobotModel* model();

  /** @brief Active kinematics plugin, or nullptr if not initialized. */
  common::KinematicsInterface* kinematics();

  /** @brief Shared ownership of the kinematics plugin (may be empty). */
  common::KinematicsInterface::SharedPtr SharedKinematics() const {
    return kinematics_;
  }

  /** @brief Current model and configured limits for incoming timed paths. */
  planner::MotionPlanRequest ExecutionLimits() const;

  /** @brief Scene monitor, or nullptr if not initialized. */
  scene::SceneMonitor* scene_monitor();

  /** @brief Trajectory execution manager, or nullptr if not initialized. */
  execution::TrajectoryExecutionManager* execution_manager();

  /**
   * @brief Look up a loaded capability by name.
   * @param[in] name Capability name (e.g. "plan", "execute").
   * @return Capability pointer, or nullptr if not found.
   */
  dispatch::Capability* GetCapability(const std::string& name);

  /** @brief Effective ManipulationOptions used at Init. */
  ManipulationOptions options() const {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    return options_;
  }

  /** @brief TF stand-in: pose of @p frame in the planning / base frame. */
  void SetFramePose(const std::string& frame,
                    const automsgs::msgs::geometry_msgs::Pose& pose);
  void ClearFramePoses();

  metrics::ManipulationMetrics::Snapshot GetMetrics() const {
    return metrics::ManipulationMetrics::Instance().GetSnapshot();
  }

  /**
   * @brief Update runtime planner-related options (query_planners set params).
   * @param[in] planner_id Optional planner id override.
   * @param[in] params Key/value map (planner_id, planning_time_milliseconds, …).
   * @return true if at least one field changed.
   */
  bool SetPlannerParams(
      const std::string& planner_id,
      const std::unordered_map<std::string, std::string>& params);

  /** @brief Resolved URDF path loaded at Init (may be empty). */
  const std::string& UrdfPath() const { return urdf_path_; }

  /** @brief Inverse-dynamics solver (Pinocchio FEATURE or stub). */
  dynamics::DynamicsSolver* dynamics_solver();

  dynamics::DynamicsSolver::SharedPtr SharedDynamicsSolver() const {
    return dynamics_;
  }

 private:
  bool ResolveUrdfPath(std::string* urdf_path) const;
  bool SetupPlugins(const std::string& urdf_path, const std::string& group);

  planner::TaskPlan PreparePickPlace(
      const planner::PickPlaceRequest& request, double timeout_seconds,
      const std::function<bool()>& interrupted,
      const std::shared_ptr<scene::SimplePlanningScene>& initial,
      std::vector<planner::TaskStage>& stages);

  planner::TaskPlan PlanTaskOnScene(
      const std::vector<planner::TaskStage>& stages,
      const std::shared_ptr<scene::SimplePlanningScene>& initial,
      double timeout_seconds, const std::function<bool()>& interrupted);

  proto::MotionPlanResponse PlanOnScene(
      const planner::MotionPlanRequest& request,
      const std::shared_ptr<scene::SimplePlanningScene>& source,
      const ManipulationOptions& config, bool independent);

  bool ApplyFeedforward(
      automsgs::msgs::trajectory_msgs::JointTrajectory& traj,
      const planner::MotionPlanRequest* measured = nullptr);
  void PublishReady(bool ready);

  std::atomic<std::uint64_t> cancel_generation_{0};
  mutable std::mutex planning_mutex_;
  mutable std::mutex frames_mutex_;
  ManipulationOptions options_;
  std::string urdf_path_;
  std::shared_ptr<autolink::Node> node_;
  std::shared_ptr<const collision::LinkCollisionModel> link_shapes_;
  std::shared_ptr<model::SimpleRobotModel> model_;
  std::shared_ptr<model::SimpleRobotState> state_;
  std::shared_ptr<scene::SimplePlanningScene> scene_;
  std::shared_ptr<scene::SceneMonitor> scene_monitor_;
  std::unique_ptr<scene::OccupancyMapMonitor> occupancy_monitor_;
  common::KinematicsInterface::SharedPtr kinematics_;
  common::PlannerInterface::SharedPtr planner_;
  dynamics::DynamicsSolver::SharedPtr dynamics_;
  std::unique_ptr<planner::PlanningPipeline> pipeline_;
  std::unordered_map<std::string, std::unique_ptr<planner::PlanningPipeline>>
      pipelines_;
  std::unique_ptr<execution::TrajectoryExecutionManager> execution_;
  std::shared_ptr<execution::JointStateSubscriber> joint_states_;
  std::unique_ptr<execution::LoopbackJointDriver> loopback_;
  std::shared_ptr<autolink::Writer<automsgs::msgs::std_msgs::Bool>>
      ready_writer_;
  std::unique_ptr<dispatch::ManipulationActionServer> action_server_;
  std::shared_ptr<servo::DampedLeastSquaresCartesianServo> servo_;
  std::unique_ptr<servo::CartesianServoNode> servo_node_;
  std::shared_ptr<execution::JointTrajectoryController> servo_publisher_;
  std::shared_ptr<void> servo_twist_reader_;
  std::shared_ptr<void> servo_pose_reader_;
  std::shared_ptr<void> servo_jog_reader_;
  std::shared_ptr<void> servo_cmd_type_reader_;
  std::shared_ptr<autolink::Writer<automsgs::msgs::std_msgs::Int32>>
      servo_status_writer_;
  std::shared_ptr<
      autolink::Writer<automsgs::msgs::std_msgs::Float64MultiArray>>
      effort_command_writer_;
  std::shared_ptr<
      autolink::Writer<automsgs::msgs::trajectory_msgs::JointTrajectory>>
      display_path_writer_;
  std::unique_ptr<execution::EffortTrackingController> effort_tracker_;
  std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose>
      frame_poses_;
  std::unordered_map<std::string, dispatch::Capability::SharedPtr>
      capabilities_;
  std::atomic<bool> running_{false};
};

}  // namespace automanip
