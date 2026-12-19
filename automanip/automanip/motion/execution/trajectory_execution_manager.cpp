/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/execution/trajectory_execution_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <optional>
#include <thread>
#include <vector>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

namespace automanip {
namespace execution {
namespace {

using JointState = automsgs::msgs::sensor_msgs::JointState;
using Trajectory = automsgs::msgs::trajectory_msgs::JointTrajectory;

// A feedforward callback may fill missing efforts only. Do not let it
// change a validated route, its timing or an explicit controller command.
bool PreservesMotion(const Trajectory& input, const Trajectory& prepared) {
  const auto same = [](const auto& a, const auto& b) {
    return std::equal(a.begin(), a.end(), b.begin(), b.end());
  };
  if (input.points_size() != prepared.points_size() ||
      !same(input.joint_names(), prepared.joint_names()))
    return false;
  for (int i = 0; i < input.points_size(); ++i) {
    const auto& a = input.points(i);
    const auto& b = prepared.points(i);
    if (a.time_from_start().sec() != b.time_from_start().sec() ||
        a.time_from_start().nanosec() != b.time_from_start().nanosec() ||
        !same(a.positions(), b.positions()) ||
        !same(a.velocities(), b.velocities()) ||
        !same(a.accelerations(), b.accelerations()) ||
        (a.effort_size() && !same(a.effort(), b.effort())))
      return false;
  }
  return true;
}

// A hardware sample may include other groups and use a different joint order.
ErrorCode Compare(const JointState& desired, const JointState& actual,
                  double position_limit, double effort_limit) {
  if (actual.position_size() == 0) return ErrorCode::ROBOT_STATE_STALE;
  if (actual.name_size() != actual.position_size())
    return ErrorCode::INVALID_ROBOT_STATE;
  for (int i = 0; i < desired.name_size(); ++i) {
    int index = -1;
    for (int j = 0; j < actual.name_size(); ++j) {
      if (desired.name(i) == actual.name(j)) {
        if (index >= 0) return ErrorCode::INVALID_ROBOT_STATE;
        index = j;
      }
    }
    if (index < 0 || !std::isfinite(actual.position(index)))
      return ErrorCode::INVALID_ROBOT_STATE;
    if (position_limit > 0 &&
        std::abs(desired.position(i) - actual.position(index)) > position_limit)
      return ErrorCode::CONTROL_FAILED;
    if (effort_limit > 0 && desired.effort_size() && actual.effort_size()) {
      if (actual.effort_size() != actual.name_size() ||
          !std::isfinite(actual.effort(index)))
        return ErrorCode::INVALID_ROBOT_STATE;
      if (std::abs(desired.effort(i) - actual.effort(index)) > effort_limit)
        return ErrorCode::CONTROL_FAILED;
    }
  }
  return ErrorCode::SUCCESS;
}

}  // namespace

void TrajectoryExecutionManager::RegisterController(
    const std::string& id, common::ControllerInterface::SharedPtr controller) {
  std::lock_guard<std::mutex> lock(mutex_);
  controllers_[id] = std::move(controller);
  if (active_id_.empty()) {
    active_id_ = id;
  }
}

void TrajectoryExecutionManager::SetActiveController(const std::string& id) {
  std::lock_guard<std::mutex> lock(mutex_);
  active_id_ = id;
}

void TrajectoryExecutionManager::SetHardwareGroups(
    std::vector<std::string> arm, std::string gripper_id,
    std::vector<std::string> gripper) {
  std::lock_guard<std::mutex> lock(mutex_);
  arm_joints_ = std::move(arm);
  gripper_id_ = std::move(gripper_id);
  gripper_joints_ = std::move(gripper);
}

void TrajectoryExecutionManager::SetDeviationHook(DeviationHook hook) {
  std::lock_guard<std::mutex> lock(mutex_);
  deviation_hook_ = std::move(hook);
}

void TrajectoryExecutionManager::SetStateProvider(StateProvider provider) {
  std::lock_guard<std::mutex> lock(mutex_);
  state_provider_ = std::move(provider);
}

void TrajectoryExecutionManager::SetEffortFeedforwardHook(
    EffortFeedforwardHook hook) {
  std::lock_guard<std::mutex> lock(mutex_);
  effort_hook_ = std::move(hook);
}

void TrajectoryExecutionManager::SetSceneValidityChecker(
    SceneValidityChecker checker, SceneRevision revision) {
  std::lock_guard<std::mutex> lock(mutex_);
  scene_checker_ = std::move(checker);
  scene_revision_ = std::move(revision);
}

void TrajectoryExecutionManager::SetTimingContext(TimingContext provider) {
  std::lock_guard<std::mutex> lock(mutex_);
  timing_context_ = std::move(provider);
}

void TrajectoryExecutionManager::SetFeedback(Feedback feedback,
                                             double goal_tolerance,
                                             Clock::duration maximum_age) {
  std::lock_guard<std::mutex> lock(mutex_);
  feedback_ = std::move(feedback);
  goal_tolerance_ = goal_tolerance;
  maximum_age_ = maximum_age;
}

ErrorCode TrajectoryExecutionManager::Execute(
    const Trajectory& original, bool replace,
    const std::function<bool()>& interrupted, std::uint32_t retries,
    const Replan& replan, const PrepareEffort& prepare) {
  return ExecuteImpl(original, replace, interrupted, retries, replan, nullptr,
                     prepare);
}

ErrorCode TrajectoryExecutionManager::ResolveControllerLocked(
    const Trajectory& original, bool& gripper,
    common::ControllerInterface::SharedPtr& controller) const {
  const auto matches = [&](const auto& joints) {
    return std::is_permutation(joints.begin(), joints.end(),
                               original.joint_names().begin(),
                               original.joint_names().end());
  };
  gripper = !gripper_id_.empty() && matches(gripper_joints_);
  if (!gripper && ((!arm_joints_.empty() && !matches(arm_joints_)) ||
                   (!gripper_id_.empty() && active_id_ == gripper_id_))) {
    return ErrorCode::INVALID_GROUP_NAME;
  }
  auto it = controllers_.find(gripper ? gripper_id_ : active_id_);
  if (it == controllers_.end() || !it->second) return ErrorCode::CONTROL_FAILED;
  controller = it->second;
  return ErrorCode::SUCCESS;
}

ErrorCode TrajectoryExecutionManager::ExecuteSequence(
    const std::vector<SequenceStep>& steps,
    const std::function<bool()>& interrupted) {
  if (steps.empty()) return ErrorCode::INVALID_MOTION_PLAN;
  std::unique_lock<std::timed_mutex> owner(execution_mutex_, std::try_to_lock);
  if (!owner) return ErrorCode::PREEMPTED;
  TimingContext timing;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!feedback_ || !scene_revision_ || !scene_checker_ ||
        !(goal_tolerance_ > 0))
      return ErrorCode::CONTROL_FAILED;
    timing = timing_context_;
    cancel_ = false;
    executing_ = true;
  }
  struct Reset {
    std::atomic<bool>& executing;
    ~Reset() { executing = false; }
  } reset{executing_};
  // A malformed later stroke must not leave the robot halfway through a task.
  std::optional<planner::MotionPlanRequest> limits;
  if (timing) limits = timing();
  for (const auto& step : steps) {
    if (cancel_ || (interrupted && interrupted())) return ErrorCode::PREEMPTED;
    if (!trajectory::ValidateTimedTrajectory(step.path,
                                             limits ? &*limits : nullptr))
      return ErrorCode::INVALID_MOTION_PLAN;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      bool gripper = false;
      common::ControllerInterface::SharedPtr controller;
      const auto code = ResolveControllerLocked(step.path, gripper, controller);
      if (code != ErrorCode::SUCCESS) return code;
    }
    if (GetTrajectoryPointTimeSeconds(step.path, step.path.points_size() - 1) >=
        timeout_s_)
      return ErrorCode::TIMED_OUT;
  }
  for (const auto& step : steps) {
    if (cancel_ || (interrupted && interrupted())) return ErrorCode::PREEMPTED;
    const auto code =
        ExecuteImpl(step.path, false, interrupted, 0, {}, &step, step.prepare);
    if (code != ErrorCode::SUCCESS) return code;
  }
  return cancel_ || (interrupted && interrupted()) ? ErrorCode::PREEMPTED
                                                   : ErrorCode::SUCCESS;
}

ErrorCode TrajectoryExecutionManager::ExecuteImpl(
    const Trajectory& original, bool replace,
    const std::function<bool()>& interrupted, std::uint32_t retries,
    const Replan& replan, const SequenceStep* sequence_step,
    const PrepareEffort& prepare) {
  TimingContext timing;
  {
    std::lock_guard<std::mutex> guard(mutex_);
    timing = timing_context_;
  }
  std::optional<planner::MotionPlanRequest> context;
  const auto valid = [&](const Trajectory& path) {
    if (timing) context = timing();
    return trajectory::ValidateTimedTrajectory(path,
                                               context ? &*context : nullptr);
  };
  if (!valid(original)) return ErrorCode::INVALID_MOTION_PLAN;
  if (!std::isfinite(timeout_s_) || timeout_s_ <= 0 ||
      GetTrajectoryPointTimeSeconds(original, original.points_size() - 1) >=
          timeout_s_)
    return ErrorCode::TIMED_OUT;
  if (interrupted && interrupted()) return ErrorCode::PREEMPTED;

  std::unique_lock<std::mutex> lock(mutex_);
  bool gripper = false;
  common::ControllerInterface::SharedPtr controller;
  const auto route = ResolveControllerLocked(original, gripper, controller);
  if (route != ErrorCode::SUCCESS) return route;
  // Reject malformed replacement goals before interrupting a valid motion.
  lock.unlock();
  std::unique_lock<std::timed_mutex> owner(execution_mutex_, std::defer_lock);
  if (!sequence_step && !owner.try_lock()) {
    if (!replace) return ErrorCode::PREEMPTED;
    Cancel();
    if (!owner.try_lock_for(std::chrono::milliseconds(100)))
      return ErrorCode::PREEMPTED;
  }

  lock.lock();
  const auto provider = state_provider_;
  const auto feedback = feedback_;
  const auto age = maximum_age_;
  const auto goal_limit = goal_tolerance_;
  const auto scene = sequence_step && sequence_step->scene
                         ? sequence_step->scene
                         : scene_checker_;
  if (sequence_step &&
      (!feedback || !scene || !scene_revision_ || !(goal_limit > 0)))
    return ErrorCode::CONTROL_FAILED;
  const auto revision = scene_revision_;
  const auto effort = gripper ? EffortFeedforwardHook{} : effort_hook_;
  const auto hook = deviation_hook_;
  if (sequence_step && cancel_) return ErrorCode::PREEMPTED;
  running_controller_ = controller;
  if (!sequence_step) cancel_ = false;
  executing_ = true;
  lock.unlock();

  auto stopping = [&] { return cancel_ || (interrupted && interrupted()); };
  JointState arrival;
  bool dispatched = false;
  const auto deadline =
      Clock::now() + std::chrono::duration<double>(timeout_s_);
  const auto invalidated =
      ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE;
  auto run = [&](const Trajectory& input) -> ErrorCode {
    Trajectory prepared;
    std::uint64_t effort_revision = 0;
    if (prepare) {
      if (stopping()) return ErrorCode::PREEMPTED;
      if (revision) effort_revision = revision();
      prepared = input;
      const auto status = prepare(prepared);
      if (stopping()) return ErrorCode::PREEMPTED;
      if (Clock::now() >= deadline) return ErrorCode::TIMED_OUT;
      if (status != ErrorCode::SUCCESS) return status;
      if (revision && revision() != effort_revision) return invalidated;
      if (!PreservesMotion(input, prepared) || !valid(prepared))
        return ErrorCode::INVALID_MOTION_PLAN;
    }
    const auto& trajectory = prepare ? prepared : input;
    const int last = trajectory.points_size() - 1;
    if (stopping()) return ErrorCode::PREEMPTED;
    if (!scene && !feedback && !effort && !provider) {
      const auto start = Clock::now();
      dispatched = true;
      const bool success = controller->FollowJointTrajectory(trajectory);
      if (stopping()) return ErrorCode::PREEMPTED;
      if (Clock::now() - start >= std::chrono::duration<double>(timeout_s_))
        return ErrorCode::TIMED_OUT;
      return success ? ErrorCode::SUCCESS : ErrorCode::CONTROL_FAILED;
    }
    const std::vector<std::string> names(trajectory.joint_names().begin(),
                                         trajectory.joint_names().end());
    std::uint64_t checked = 0;
    bool scanned = false;
    const auto check_remaining = [&](int first) -> ErrorCode {
      if (!revision) return ErrorCode::SUCCESS;
      const auto version = revision();
      if (prepare && version != effort_revision) return invalidated;
      if (!scene) return ErrorCode::SUCCESS;
      if (scanned && checked == version) return ErrorCode::SUCCESS;
      JointState previous;
      if (feedback) {
        const auto sample = feedback(Clock::now() - age);
        if (!sample.position_size()) return ErrorCode::ROBOT_STATE_STALE;
        previous = GroupPositions(sample, names);
        if (!previous.position_size()) return ErrorCode::INVALID_ROBOT_STATE;
      } else {
        previous = MakeJointStateFromPoint(trajectory, std::max(0, first - 1));
      }
      if (!scene(previous)) return invalidated;
      for (int index = first; index <= last; ++index) {
        const auto& target = trajectory.points(index);
        auto sample = previous;
        const int steps =
            JointEdgeSegments(previous.position(), target.positions(), 4);
        if (!steps) return ErrorCode::INVALID_MOTION_PLAN;
        for (int k = 1; k <= steps; ++k) {
          if (stopping()) return ErrorCode::PREEMPTED;
          if (Clock::now() >= deadline) return ErrorCode::TIMED_OUT;
          const double t = static_cast<double>(k) / steps;
          for (int j = 0; j < previous.position_size(); ++j) {
            sample.set_position(
                j, (1 - t) * previous.position(j) + t * target.positions(j));
          }
          if (!scene(sample)) return invalidated;
        }
        previous.Swap(&sample);
      }
      // Do not dispatch a path checked across multiple scene versions.
      if (version != revision()) return invalidated;
      scanned = true;
      checked = version;
      return ErrorCode::SUCCESS;
    };
    const auto preflight = check_remaining(0);
    if (preflight != ErrorCode::SUCCESS) return preflight;
    const auto start = Clock::now();
    if (start + std::chrono::duration<double>(
                    GetTrajectoryPointTimeSeconds(trajectory, last)) >=
        deadline)
      return ErrorCode::TIMED_OUT;
    if (feedback) {
      const auto initial = MakeJointStateFromPoint(trajectory, 0);
      const auto actual = feedback(start - age);
      const bool delayed = GetTrajectoryPointTimeSeconds(trajectory, 0) > 0;
      const auto code =
          Compare(initial, actual, delayed ? 0.0 : goal_limit, 0.0);
      if (code != ErrorCode::SUCCESS) return code;
      if (delayed && context) {
        // Check the measured approach and the transition to the next edge.
        auto measured = GroupPositions(actual, names);
        if (actual.velocity_size() == actual.name_size()) {
          for (const auto& name : names) {
            const auto it =
                std::find(actual.name().begin(), actual.name().end(), name);
            if (it == actual.name().end())
              return ErrorCode::INVALID_ROBOT_STATE;
            measured.add_velocity(actual.velocity(it - actual.name().begin()));
          }
        }
        Trajectory approach;
        AddTrajectoryPoint(&approach, measured, 0);
        *approach.add_points() = trajectory.points(0);
        if (last > 0) *approach.add_points() = trajectory.points(1);
        if (!::automanip::trajectory::ValidateTimedTrajectory(approach,
                                                              &*context))
          return ErrorCode::INVALID_MOTION_PLAN;
      }
    }
    for (int i = 0; i <= last; ++i) {
      const auto desired = MakeJointStateFromPoint(trajectory, i);
      if (stopping()) return ErrorCode::PREEMPTED;
      const auto validity = check_remaining(i);
      if (validity != ErrorCode::SUCCESS) return validity;
      if (scene && !scene(desired))
        return revision ? invalidated : ErrorCode::INVALID_MOTION_PLAN;
      const auto due =
          start + std::chrono::duration_cast<Clock::duration>(
                      std::chrono::duration<double>(
                          GetTrajectoryPointTimeSeconds(trajectory, i)));
      if (Clock::now() >= deadline) return ErrorCode::TIMED_OUT;
      Trajectory step;
      *step.mutable_joint_names() = trajectory.joint_names();
      auto* point = step.add_points();
      *point = trajectory.points(i);
      SetDurationSeconds(
          std::max(0.0,
                   std::chrono::duration<double>(due - Clock::now()).count()),
          point->mutable_time_from_start());
      if (stopping()) return ErrorCode::PREEMPTED;
      if (revision && scene && revision() != checked) return invalidated;
      if (effort && desired.effort_size()) effort(desired);
      if (stopping()) return ErrorCode::PREEMPTED;
      if (prepare && revision && revision() != effort_revision)
        return invalidated;
      dispatched = true;
      const bool submitted = controller->FollowJointTrajectory(step);
      // A concurrent cancel can reach the transport before the write finishes.
      if (cancel_) {
        controller->Cancel();
        return ErrorCode::PREEMPTED;
      }
      if (!submitted) return ErrorCode::CONTROL_FAILED;
      const auto sent = Clock::now();
      while (true) {
        if (stopping()) return ErrorCode::PREEMPTED;
        const auto current = check_remaining(i);
        if (current != ErrorCode::SUCCESS) return current;
        const auto now = Clock::now();
        if (now >= deadline) return ErrorCode::TIMED_OUT;
        if (feedback) {
          const auto status = Compare(desired, feedback(now - age), 0.0, 0.0);
          if (status != ErrorCode::SUCCESS) return status;
        }
        if (now >= due) {
          if (!feedback &&
              (!provider || (deviation_tol_ <= 0 && effort_tol_ <= 0)))
            break;
          const bool final = feedback && i == last;
          const auto actual =
              feedback ? feedback(final ? std::max(due, sent) : now - age)
                       : provider();
          const auto code =
              Compare(desired, actual, final ? goal_limit : deviation_tol_,
                      effort_tol_);
          if (code == ErrorCode::SUCCESS) {
            if (sequence_step && final) {
              if (!scene(actual)) return invalidated;
              arrival = actual;
            }
            break;
          }
          if (!final || code == ErrorCode::INVALID_ROBOT_STATE) {
            if (hook) hook(desired, actual);
            return code;
          }
        }
        std::this_thread::sleep_until(
            now < due ? std::min(due, now + std::chrono::milliseconds(5))
                      : now + std::chrono::milliseconds(5));
      }
    }
    return ErrorCode::SUCCESS;
  };
  auto result = run(original);
  while (result == invalidated && retries && replan && feedback) {
    if (stopping()) {
      result = ErrorCode::PREEMPTED;
      break;
    }
    if (dispatched && !controller->CancelForReplan()) {
      result = ErrorCode::CONTROL_FAILED;
      break;
    }
    dispatched = false;
    --retries;
    const auto since = Clock::now();
    const auto names = std::vector<std::string>(original.joint_names().begin(),
                                                original.joint_names().end());
    JointState stopped;
    result = ErrorCode::ROBOT_STATE_STALE;
    while (Clock::now() < since + age) {
      if (stopping()) {
        result = ErrorCode::PREEMPTED;
        break;
      }
      if (Clock::now() >= deadline) {
        result = ErrorCode::TIMED_OUT;
        break;
      }
      const auto actual = feedback(since);
      if (actual.position_size()) {
        stopped = GroupPositions(actual, names);
        if (!stopped.position_size() ||
            actual.velocity_size() != actual.name_size()) {
          result = ErrorCode::INVALID_ROBOT_STATE;
          break;
        }
        bool stationary = true;
        for (int j = 0; j < actual.name_size(); ++j) {
          if (std::find(names.begin(), names.end(), actual.name(j)) ==
              names.end())
            continue;
          if (!(std::abs(actual.velocity(j)) <= 0.01)) stationary = false;
        }
        result = stationary ? ErrorCode::SUCCESS : ErrorCode::CONTROL_FAILED;
        if (stationary) break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (result != ErrorCode::SUCCESS) break;
    if (stopping()) {
      result = ErrorCode::PREEMPTED;
      break;
    }
    if (Clock::now() >= deadline) {
      result = ErrorCode::TIMED_OUT;
      break;
    }
    Trajectory replacement;
    result = replan(stopped, &replacement);
    if (stopping()) {
      result = ErrorCode::PREEMPTED;
      break;
    }
    if (Clock::now() >= deadline) {
      result = ErrorCode::TIMED_OUT;
      break;
    }
    if (result != ErrorCode::SUCCESS) break;
    if (!valid(replacement) ||
        replacement.joint_names_size() != original.joint_names_size() ||
        !std::equal(names.begin(), names.end(),
                    replacement.joint_names().begin()) ||
        GetTrajectoryPointTimeSeconds(replacement, 0) != 0 ||
        Compare(MakeJointStateFromPoint(replacement, 0), stopped,
                goal_limit > 0 ? goal_limit : 0.01,
                0.0) != ErrorCode::SUCCESS) {
      result = ErrorCode::INVALID_MOTION_PLAN;
      break;
    }
    result = run(replacement);
  }
  lock.lock();
  if (dispatched && !cancel_ && result != ErrorCode::SUCCESS)
    controller->Cancel();
  running_controller_.reset();
  if (!sequence_step) executing_ = false;
  const bool canceled = cancel_;
  lock.unlock();
  if (sequence_step && result == ErrorCode::SUCCESS && sequence_step->arrived) {
    if (!arrival.position_size()) return ErrorCode::ROBOT_STATE_STALE;
    result = sequence_step->arrived(arrival);
  }
  if (canceled) return ErrorCode::PREEMPTED;
  return result;
}

ErrorCode TrajectoryExecutionManager::ReplaceAndExecute(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory) {
  return Execute(trajectory, true);
}

void TrajectoryExecutionManager::Cancel() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (executing_ && !cancel_.exchange(true) && running_controller_) {
    running_controller_->Cancel();
  }
}

}  // namespace execution
}  // namespace automanip
