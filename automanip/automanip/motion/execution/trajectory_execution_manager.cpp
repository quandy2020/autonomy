/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/motion/execution/trajectory_execution_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <unordered_set>

#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace execution {
namespace {

using JointState = automsgs::msgs::sensor_msgs::JointState;
using Trajectory = automsgs::msgs::trajectory_msgs::JointTrajectory;

bool ValidTrajectory(const Trajectory& trajectory) {
  const int count = trajectory.joint_names_size();
  std::unordered_set<std::string> names;
  for (const auto& name : trajectory.joint_names()) {
    if (name.empty() || !names.insert(name).second) return false;
  }
  auto valid = [count](const auto& values) {
    return (values.empty() || values.size() == count) &&
           std::all_of(values.begin(), values.end(),
                       [](double value) { return std::isfinite(value); });
  };
  double previous = -1.0;
  for (const auto& point : trajectory.points()) {
    const double time = GetDurationSeconds(point.time_from_start());
    if (point.time_from_start().nanosec() < 0 || time < 0 || time <= previous ||
        point.time_from_start().nanosec() >= 1000000000 ||
        point.positions_size() != count || !valid(point.positions()) ||
        !valid(point.velocities()) || !valid(point.accelerations()) ||
        !valid(point.effort()))
      return false;
    previous = time;
  }
  return count > 0 && trajectory.points_size() > 0;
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
    SceneValidityChecker checker) {
  std::lock_guard<std::mutex> lock(mutex_);
  scene_checker_ = std::move(checker);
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
    const Trajectory& trajectory, bool replace,
    const std::function<bool()>& interrupted) {
  if (!ValidTrajectory(trajectory)) return ErrorCode::INVALID_MOTION_PLAN;
  const int last = trajectory.points_size() - 1;
  if (GetTrajectoryPointTimeSeconds(trajectory, last) >= timeout_s_)
    return ErrorCode::TIMED_OUT;

  std::unique_lock<std::timed_mutex> owner(execution_mutex_, std::try_to_lock);
  if (!owner) {
    if (!replace) return ErrorCode::PREEMPTED;
    Cancel();
    if (!owner.try_lock_for(std::chrono::milliseconds(100)))
      return ErrorCode::PREEMPTED;
  }

  std::unique_lock<std::mutex> lock(mutex_);
  auto it = controllers_.find(active_id_);
  if (it == controllers_.end() || !it->second) return ErrorCode::CONTROL_FAILED;
  const auto controller = it->second;
  const auto provider = state_provider_;
  const auto feedback = feedback_;
  const auto age = maximum_age_;
  const auto goal_limit = goal_tolerance_;
  const auto scene = scene_checker_;
  const auto effort = effort_hook_;
  const auto hook = deviation_hook_;
  running_controller_ = controller;
  cancel_ = false;
  executing_ = true;
  lock.unlock();

  auto stopping = [&] { return cancel_ || (interrupted && interrupted()); };
  bool dispatched = false;
  auto run = [&]() -> ErrorCode {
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
    const auto start = Clock::now();
    const auto deadline = start + std::chrono::duration<double>(timeout_s_);
    if (feedback) {
      const auto initial = MakeJointStateFromPoint(trajectory, 0);
      const auto code = Compare(
          initial, feedback(start - age),
          GetTrajectoryPointTimeSeconds(trajectory, 0) == 0 ? goal_limit : 0.0,
          0.0);
      if (code != ErrorCode::SUCCESS) return code;
    }
    for (int i = 0; i <= last; ++i) {
      const auto desired = MakeJointStateFromPoint(trajectory, i);
      if (stopping()) return ErrorCode::PREEMPTED;
      if (scene && !scene(desired)) return ErrorCode::INVALID_MOTION_PLAN;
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
      if (effort && desired.effort_size()) effort(desired);
      if (stopping()) return ErrorCode::PREEMPTED;
      dispatched = true;
      if (!controller->FollowJointTrajectory(step))
        return ErrorCode::CONTROL_FAILED;
      const auto sent = Clock::now();
      while (true) {
        if (stopping()) return ErrorCode::PREEMPTED;
        const auto now = Clock::now();
        if (now >= deadline) return ErrorCode::TIMED_OUT;
        if (feedback && !feedback(now - age).position_size())
          return ErrorCode::ROBOT_STATE_STALE;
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
          if (code == ErrorCode::SUCCESS) break;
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
  const auto result = run();
  lock.lock();
  running_controller_.reset();
  executing_ = false;
  const bool canceled = cancel_;
  lock.unlock();
  if (canceled) return ErrorCode::PREEMPTED;
  if (dispatched && result != ErrorCode::SUCCESS) controller->Cancel();
  return result;
}

ErrorCode TrajectoryExecutionManager::ReplaceAndExecute(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory) {
  return Execute(trajectory, true);
}

void TrajectoryExecutionManager::Cancel() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_controller_ && !cancel_.exchange(true)) {
    running_controller_->Cancel();
  }
}

}  // namespace execution
}  // namespace automanip
