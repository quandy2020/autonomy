/*
 * Copyright 2026 The Openbot Authors
 */

/**
 * @file trajectory_execution_manager.hpp
 * @brief Coordinates active controllers and trajectory execute / replace / cancel.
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

#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>

#include "automanip/model/error_codes.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"
#include "automanip/common/controller_interface.hpp"


namespace automanip {
namespace execution {

/**
 * @brief Thin MoveIt-style trajectory execution manager over ControllerInterface
 *        plugins (active controller, timeout, replace/preempt, deviation).
 */
class TrajectoryExecutionManager {
 public:
  /**
   * @brief Optional hook when desired vs actual joint state diverge.
   */
  using DeviationHook =
      std::function<void(const automsgs::msgs::sensor_msgs::JointState& desired,
                         const automsgs::msgs::sensor_msgs::JointState& actual)>;

  /** @brief Provides the latest measured joint state (e.g. JointStateSubscriber). */
  using StateProvider = std::function<automsgs::msgs::sensor_msgs::JointState()>;

  /**
   * @brief Optional hook when commanded waypoint includes efforts.
   * Controllers / drivers may apply torque bias before position tracking.
   */
  using EffortFeedforwardHook =
      std::function<void(const automsgs::msgs::sensor_msgs::JointState& commanded)>;

  using SceneRevision = std::function<std::uint64_t()>;

  /**
   * @brief Optional mid-execution scene validity (MoveIt collision monitor lite).
   *
   * Invoked with the commanded joint state before / during tracking.
   * Return false to abort Execute with ErrorCode::INVALID_MOTION_PLAN.
   * @param commanded Joint state about to be (or being) tracked.
   * @return true if the scene remains valid for @p commanded.
   */
  using SceneValidityChecker =
      std::function<bool(const automsgs::msgs::sensor_msgs::JointState& commanded)>;

  /**
   * @brief Register a controller instance under @p id.
   * @param[in] id Lookup key (also becomes active if none set).
   * @param[in] controller Non-null controller plugin.
   */
  void RegisterController(const std::string& id,
                          common::ControllerInterface::SharedPtr controller);

  /**
   * @brief Select which registered controller FollowJointTrajectory uses.
   * @param[in] id Previously registered controller id.
   */
  void SetActiveController(const std::string& id);

  /** @brief Restrict hardware dispatch to complete arm or gripper groups. */
  void SetHardwareGroups(std::vector<std::string> arm, std::string gripper_id,
                         std::vector<std::string> gripper);

  /**
   * @brief Install a deviation callback (optional).
   * @param[in] hook Functor or empty to clear.
   */
  void SetDeviationHook(DeviationHook hook);

  /**
   * @brief Install measured-state provider used for deviation checks.
   * @param[in] provider Returns latest automsgs::msgs::sensor_msgs::JointState; empty clears monitoring.
   */
  void SetStateProvider(StateProvider provider);

  using TimingContext = std::function<planner::MotionPlanRequest()>;

  /** @brief Fetch current model and motion limits before each dispatch or retry. */
  void SetTimingContext(TimingContext provider);

  using Clock = std::chrono::steady_clock;
  using Feedback = std::function<automsgs::msgs::sensor_msgs::JointState(
      Clock::time_point)>;

  /** @brief Require recent samples and confirm arrival with post-goal feedback. */
  void SetFeedback(Feedback feedback, double goal_tolerance,
                   Clock::duration maximum_age);

  /** @brief Optional hook when commanded waypoint includes efforts. */
  void SetEffortFeedforwardHook(EffortFeedforwardHook hook);

  /**
   * @brief Optional mid-execution collision / scene validity gate.
   * @param[in] checker Functor returning false to abort; empty clears the gate.
   */
  void SetSceneValidityChecker(SceneValidityChecker checker,
                               SceneRevision revision = {});

  using Replan = std::function<ErrorCode(
      const automsgs::msgs::sensor_msgs::JointState& stopped,
      automsgs::msgs::trajectory_msgs::JointTrajectory* replacement)>;

  /**
   * @brief Max per-joint |desired−actual| before failure (0 disables checks).
   * @param[in] tol Tolerance in rad or meters depending on joint type.
   */
  void SetDeviationTolerance(double tol) { deviation_tol_ = tol; }

  /**
   * @brief Max per-joint |cmd_effort−actual_effort| when both present (0=off).
   */
  void SetEffortTrackingTolerance(double tol) { effort_tol_ = tol; }

  /**
   * @brief Maximum wall time allowed for a single Execute.
   * @param[in] seconds Timeout in seconds.
   */
  void SetTimeout(double seconds) { timeout_s_ = seconds; }

  using Trajectory = automsgs::msgs::trajectory_msgs::JointTrajectory;
  using PrepareEffort = std::function<ErrorCode(Trajectory&)>;

  /**
   * @brief Execute a trajectory on the active controller.
   * @param[in] trajectory Joint-space path.
   * @param[in] replace If true and already executing, cancel then start new.
   *                    If false and busy, return ErrorCode::PREEMPTED.
   * @param[in] interrupted Optional action cancellation or preemption check.
   * @param[in] retries Additional plans allowed after scene invalidation.
   * @param[in] replan Generate a new path from fresh stationary feedback.
   * @param[in] prepare Fill effort under controller ownership on every attempt.
   * A scene revision change invalidates these commands and requires replanning.
   * @return ErrorCode::SUCCESS on success; control / preempt / timeout codes
   *         otherwise.
   */
  ErrorCode Execute(
      const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
      bool replace = false, const std::function<bool()>& interrupted = {},
      std::uint32_t retries = 0, const Replan& replan = {},
      const PrepareEffort& prepare = {});

  using State = automsgs::msgs::sensor_msgs::JointState;
  struct SequenceStep {
    Trajectory path;
    // A task-specific collision view with temporary contact permissions.
    SceneValidityChecker scene;
    std::function<ErrorCode(const State&)> arrived;
    // Runs under sequence ownership after the preceding arrival commit.
    // Populate effort on a private copy before final execution validation.
    PrepareEffort prepare;
  };

  /** @brief Hold controller ownership across all steps, including feedback
   * commits. Requires measured feedback and a revisioned scene. No automatic
   * retries.
   */
  ErrorCode ExecuteSequence(const std::vector<SequenceStep>& steps,
                            const std::function<bool()>& interrupted = {});

  /**
   * @brief Alias for Execute with replace=true (preempt current goal).
   * @param[in] trajectory Joint-space path that preempts the current goal.
   * @return Same codes as Execute.
   */
  ErrorCode ReplaceAndExecute(const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory);

  /** @brief Cancel the active controller goal and clear the executing flag. */
  void Cancel();

  /** @brief Whether Execute currently holds the executing latch. */
  bool IsExecuting() const { return executing_.load(); }

 private:
  ErrorCode ResolveControllerLocked(
      const Trajectory& original, bool& gripper,
      common::ControllerInterface::SharedPtr& controller) const;
  ErrorCode ExecuteImpl(const Trajectory& original, bool replace,
                        const std::function<bool()>& interrupted,
                        std::uint32_t retries, const Replan& replan,
                        const SequenceStep* step, const PrepareEffort& prepare);
  std::timed_mutex execution_mutex_;
  common::ControllerInterface::SharedPtr running_controller_;
  Feedback feedback_;
  TimingContext timing_context_;
  double goal_tolerance_ = 0.0;
  Clock::duration maximum_age_{};

  std::unordered_map<std::string, common::ControllerInterface::SharedPtr>
      controllers_;
  std::string active_id_;
  std::vector<std::string> arm_joints_;
  std::string gripper_id_;
  std::vector<std::string> gripper_joints_;
  DeviationHook deviation_hook_;
  EffortFeedforwardHook effort_hook_;
  StateProvider state_provider_;
  SceneValidityChecker scene_checker_;
  SceneRevision scene_revision_;
  double deviation_tol_ = 0.0;
  double effort_tol_ = 0.0;
  double timeout_s_ = 30.0;
  std::atomic<bool> executing_{false};
  std::atomic<bool> cancel_{false};
  mutable std::mutex mutex_;
};

}  // namespace execution
}  // namespace automanip
