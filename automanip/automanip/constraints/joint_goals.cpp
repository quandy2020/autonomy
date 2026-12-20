// Copyright 2026 The Openbot Authors
#include "automanip/constraints/joint_goals.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip::constraints {
namespace {
using State = automsgs::msgs::sensor_msgs::JointState;
using Goal = automsgs::msgs::moveit_msgs::Constraints;

struct Interval {
  int index;
  double center;
  double lower;
  double upper;
  bool continuous;
};

struct Candidate {
  State target;
  std::vector<Interval> bounds;

  bool Contains(const State& state) const {
    if (state.position_size() != target.position_size()) return false;
    for (const auto& bound : bounds) {
      double q = state.position(bound.index);
      if (bound.continuous) q = model::NearestAngle(bound.center, q);
      if (!std::isfinite(q) || q < bound.lower - 1e-10 ||
          q > bound.upper + 1e-10)
        return false;
    }
    return true;
  }
};

bool ValidGoal(const Goal& goal, const std::vector<std::string>& names) {
  if (!goal.joint_constraints_size() || goal.visibility_constraints_size() ||
      goal.position_constraints_size() || goal.orientation_constraints_size())
    return false;
  for (const auto& c : goal.joint_constraints()) {
    if (std::find(names.begin(), names.end(), c.joint_name()) == names.end() ||
        !std::isfinite(c.position()) || !std::isfinite(c.tolerance_above()) ||
        !std::isfinite(c.tolerance_below()) || c.tolerance_above() < 0 ||
        c.tolerance_below() < 0 || !std::isfinite(c.weight()) || c.weight() < 0)
      return false;
  }
  return true;
}

// Keep omitted joints at their starting positions. A supplied endpoint or
// reference is binding, so never clamp it into an unrelated alternative.
bool Resolve(const planner::MotionPlanRequest& request, const Goal& goal,
             const State& initial, bool fixed, Candidate* candidate) {
  candidate->target = initial;
  for (int i = 0; i < initial.name_size(); ++i) {
    const auto& name = initial.name(i);
    const bool continuous = model::IsContinuousJoint(request.model.get(), name);
    double lower = -std::numeric_limits<double>::infinity();
    double upper = std::numeric_limits<double>::infinity();
    const auto* limit =
        request.model ? request.model->GetJointLimits(name) : nullptr;
    if (limit && limit->has_position_limits()) {
      lower = limit->min_position();
      upper = limit->max_position();
    }
    double center = initial.position(i);
    bool constrained = false;
    for (const auto& c : goal.joint_constraints()) {
      if (c.joint_name() != name) continue;
      const double q =
          continuous ? model::NearestAngle(center, c.position()) : c.position();
      if (!std::isfinite(q)) return false;
      if (!constrained) center = q;
      constrained = true;
      lower = std::max(lower, q - c.tolerance_below());
      upper = std::min(upper, q + c.tolerance_above());
    }
    if (!constrained) continue;
    // A terminal state must also lie in the path constraint interval.
    for (const auto& c : request.pb.joint_constraints()) {
      if (c.joint_name() != name) continue;
      lower = std::max(lower, c.position() - c.tolerance_below());
      upper = std::min(upper, c.position() + c.tolerance_above());
    }
    if (!(lower <= upper) || !std::isfinite(lower) || !std::isfinite(upper))
      return false;
    candidate->bounds.push_back({i, center, lower, upper, continuous});
    if (!fixed)
      candidate->target.set_position(i, std::clamp(center, lower, upper));
  }
  return candidate->Contains(candidate->target);
}

// Try the closest point and the two corners only when the nominal target
// collides. Full path and constraint validation still runs in the solver.
bool SelectEndpoint(const planner::MotionPlanRequest& request, bool fixed,
                    Candidate* candidate) {
  if (!request.scene || request.scene->IsStateValid(candidate->target))
    return true;
  if (fixed) return false;
  for (int choice = 0; choice < 3; ++choice) {
    for (const auto& bound : candidate->bounds) {
      double q = request.pb.start_state().position(bound.index);
      if (choice == 1) q = bound.lower;
      if (choice == 2) q = bound.upper;
      candidate->target.set_position(bound.index,
                                     std::clamp(q, bound.lower, bound.upper));
    }
    if (candidate->Contains(candidate->target) &&
        request.scene->IsStateValid(candidate->target))
      return true;
  }
  return false;
}

proto::MotionPlanResponse Failure(ErrorCode code, const std::string& error) {
  proto::MotionPlanResponse response;
  response.set_error_code(code);
  response.set_error(error);
  return response;
}
}  // namespace

proto::MotionPlanResponse PlanJointGoals(
    const planner::MotionPlanRequest& request,
    const std::function<
        proto::MotionPlanResponse(const planner::MotionPlanRequest&)>& solve) {
  const auto started = std::chrono::steady_clock::now();
  const auto& pb = request.pb;
  const auto remaining = [&] {
    return pb.planning_time() - std::chrono::duration<double>(
                                    std::chrono::steady_clock::now() - started)
                                    .count();
  };
  if (request.StopRequested())
    return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
  if (pb.has_goal_pose() || pb.cartesian_waypoints_size() ||
      pb.sequence_size() || !std::isfinite(pb.planning_time()) ||
      pb.planning_time() < 0 || pb.max_attempts() < 0)
    return Failure(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                   "Invalid joint goal request");
  const auto& start = pb.start_state();
  const std::vector<std::string> names(start.name().begin(),
                                       start.name().end());
  State initial = GroupPositions(start, names);
  if (!initial.position_size() ||
      !model::PrepareJointGoal(request.model.get(), start, &initial))
    return Failure(ErrorCode::INVALID_ROBOT_STATE,
                   "Joint goals require a complete named start");
  const bool explicit_goal =
      pb.goal_state().position_size() || pb.goal_state().name_size();
  if (explicit_goal) {
    auto goal = pb.goal_state();
    if (!model::PrepareJointGoal(request.model.get(), start, &goal))
      return Failure(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                     "Invalid explicit joint goal");
    *initial.mutable_position() = goal.position();
  } else if (pb.has_reference_trajectory()) {
    const auto& path = pb.reference_trajectory();
    if (path.points_size() < 2)
      return Failure(ErrorCode::INVALID_MOTION_PLAN,
                     "Missing reference endpoint");
    initial = GroupPositions(
        MakeJointStateFromPoint(path, path.points_size() - 1), names);
    if (!model::PrepareJointGoal(request.model.get(), start, &initial))
      return Failure(ErrorCode::INVALID_MOTION_PLAN,
                     "Invalid reference endpoint");
  }
  const bool fixed = explicit_goal || pb.has_reference_trajectory();
  bool blocked = false;
  std::vector<Candidate> candidates;
  for (const auto& goal : pb.goal_constraints()) {
    if (!ValidGoal(goal, names))
      return Failure(
          ErrorCode::INVALID_GOAL_CONSTRAINTS,
          "Expected finite joint goal constraints for the planning group");
    Candidate candidate;
    if (request.StopRequested())
      return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
    if (pb.planning_time() > 0 && remaining() <= 0)
      return Failure(ErrorCode::TIMED_OUT, "Joint goal deadline exceeded");
    if (!Resolve(request, goal, initial, fixed, &candidate)) continue;
    if (!SelectEndpoint(request, fixed, &candidate)) {
      blocked = true;
      continue;
    }
    candidates.push_back(std::move(candidate));
  }
  if (request.StopRequested())
    return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
  if (pb.planning_time() > 0 && remaining() <= 0)
    return Failure(ErrorCode::TIMED_OUT, "Joint goal deadline exceeded");
  if (candidates.empty() && blocked)
    return Failure(ErrorCode::GOAL_IN_COLLISION,
                   "All sampled joint goals are in collision");
  if (candidates.empty())
    return Failure(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                   "No compatible joint goal interval");

  if (!solve)
    return Failure(ErrorCode::PLANNING_FAILED, "No joint goal solver");
  auto branch = request;
  branch.pb.clear_goal_constraints();
  int attempts = pb.max_attempts();
  int count = static_cast<int>(candidates.size());
  if (attempts) count = std::min(attempts, count);
  proto::MotionPlanResponse result;
  for (int i = 0; i < count; ++i) {
    if (request.StopRequested())
      return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
    if (pb.planning_time() > 0) {
      const double left = remaining();
      if (left <= 0)
        return Failure(ErrorCode::TIMED_OUT, "Joint goal deadline exceeded");
      branch.pb.set_planning_time(left / (count - i));
    }
    if (attempts) {
      const int share = attempts / (count - i);
      branch.pb.set_max_attempts(share);
      attempts -= share;
    }
    const auto& candidate = candidates[i];
    *branch.pb.mutable_goal_state() = candidate.target;
    result = solve(branch);
    if (result.error_code() == ErrorCode::PREEMPTED || request.StopRequested())
      return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
    if (pb.planning_time() > 0 && remaining() <= 0)
      return Failure(ErrorCode::TIMED_OUT, "Joint goal deadline exceeded");
    if (result.success()) {
      const auto& path = result.trajectory();
      if (path.points_size() &&
          candidate.Contains(GroupPositions(
              MakeJointStateFromPoint(path, path.points_size() - 1), names)))
        return result;
      result =
          Failure(ErrorCode::INVALID_MOTION_PLAN,
                  "Final endpoint violates the selected joint goal interval");
    }
    result.clear_trajectory();
  }
  return result;
}

}  // namespace automanip::constraints
