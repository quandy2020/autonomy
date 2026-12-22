// Copyright 2026 The Openbot Authors
#include "automanip/constraints/joint_goals.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"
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

bool IsCartesianGoal(const Goal& goal) {
  return !goal.visibility_constraints_size() &&
         (goal.position_constraints_size() ||
          goal.orientation_constraints_size());
}

automsgs::msgs::geometry_msgs::Pose ConstraintPose(const Goal& goal,
                                                    int index) {
  if (index < goal.position_constraints_size()) {
    return goal.position_constraints(index).target().pose();
  }
  auto pose = model::IdentityPose();
  if (index < goal.orientation_constraints_size()) {
    const auto& orientation = goal.orientation_constraints(index);
    if (orientation.has_orientation()) {
      *pose.mutable_orientation() = orientation.orientation();
    } else if (orientation.has_target()) {
      *pose.mutable_orientation() = orientation.target().pose().orientation();
    }
  }
  return pose;
}

std::string ConstraintLink(const Goal& goal, int index) {
  if (index < goal.position_constraints_size()) {
    return goal.position_constraints(index).link_name();
  }
  if (index < goal.orientation_constraints_size()) {
    return goal.orientation_constraints(index).link_name();
  }
  return {};
}

int CartesianCount(const Goal& goal) {
  return std::max(goal.position_constraints_size(),
                  goal.orientation_constraints_size());
}

bool SameCartesianLink(const Goal& goal) {
  std::string link;
  bool set = false;
  const int n = CartesianCount(goal);
  for (int i = 0; i < n; ++i) {
    const auto name = ConstraintLink(goal, i);
    if (!set) {
      link = name;
      set = true;
      continue;
    }
    if (name != link) return false;
  }
  return set;
}

bool MergeSameLinkIk(const planner::MotionPlanRequest& request,
                     const Goal& goal, double timeout, State* merged) {
  if (!merged || !SameCartesianLink(goal) || !request.kinematics) return false;
  const int n = CartesianCount(goal);
  if (n <= 0) return false;
  State seed = request.pb.start_state();
  if (request.pb.goal_state().position_size()) seed = request.pb.goal_state();
  const double slice = timeout > 0 ? timeout / static_cast<double>(n) : 0.05;
  for (int i = 0; i < n; ++i) {
    State solution;
    const auto code = kinematics::SearchValidIK(
        request, ConstraintPose(goal, i), seed, std::max(slice, 0.01),
        &solution);
    if (code != ErrorCode::SUCCESS) return false;
    seed.Swap(&solution);
  }
  *merged = seed;
  return merged->position_size() > 0;
}

void ApplyCartesianGoal(planner::MotionPlanRequest* branch, const Goal& goal,
                        double timeout) {
  State merged;
  if (MergeSameLinkIk(*branch, goal, timeout, &merged)) {
    *branch->pb.mutable_goal_state() = merged;
    branch->pb.clear_goal_pose();
    return;
  }
  if (goal.position_constraints_size()) {
    *branch->pb.mutable_goal_pose() =
        goal.position_constraints(0).target().pose();
  } else if (goal.orientation_constraints_size()) {
    auto pose = branch->pb.has_goal_pose() ? branch->pb.goal_pose()
                                           : model::IdentityPose();
    const auto& orientation = goal.orientation_constraints(0);
    if (orientation.has_orientation()) {
      *pose.mutable_orientation() = orientation.orientation();
    } else {
      *pose.mutable_orientation() = orientation.target().pose().orientation();
    }
    *branch->pb.mutable_goal_pose() = pose;
  }
}

bool LinkPose(const planner::MotionPlanRequest& request, const State& state,
              const std::string& link,
              automsgs::msgs::geometry_msgs::Pose* pose) {
  if (request.link_tree && !link.empty() &&
      request.link_tree->GetLinkPose(state, link, pose)) {
    return true;
  }
  return request.kinematics && request.kinematics->GetPositionFK(state, pose);
}

bool EndpointSatisfies(const planner::MotionPlanRequest& request,
                       const proto::MotionPlanResponse& result,
                       const Goal& goal) {
  if (!result.success() || result.trajectory().points_size() == 0) return false;
  const auto last = MakeJointStateFromPoint(
      result.trajectory(), result.trajectory().points_size() - 1);
  for (const auto& joint : goal.joint_constraints()) {
    bool found = false;
    for (int i = 0; i < last.name_size() && i < last.position_size(); ++i) {
      if (last.name(i) != joint.joint_name()) continue;
      if (!SatisfiesJointConstraint(joint, request.model.get(),
                                    last.position(i)))
        return false;
      found = true;
      break;
    }
    if (!found && last.name_size() == 0) continue;
    if (!found) return false;
  }
  for (const auto& constraint : goal.position_constraints()) {
    automsgs::msgs::geometry_msgs::Pose pose;
    if (!LinkPose(request, last, constraint.link_name(), &pose)) return false;
    if (!SatisfiesPositionConstraint(constraint, pose)) return false;
  }
  for (const auto& constraint : goal.orientation_constraints()) {
    automsgs::msgs::geometry_msgs::Pose pose;
    if (!LinkPose(request, last, constraint.link_name(), &pose)) return false;
    if (!SatisfiesOrientationConstraint(constraint, pose)) return false;
  }
  return true;
}
}  // namespace

proto::MotionPlanResponse PlanCartesianGoals(
    const planner::MotionPlanRequest& request,
    const std::function<
        proto::MotionPlanResponse(const planner::MotionPlanRequest&)>& solve) {
  if (!solve) {
    return Failure(ErrorCode::PLANNING_FAILED, "No Cartesian goal solver");
  }
  auto branch = request;
  branch.pb.clear_goal_constraints();
  proto::MotionPlanResponse result;
  bool any = false;
  const double timeout = request.pb.planning_time() > 0
                             ? std::min(0.05, request.pb.planning_time())
                             : 0.05;
  for (const auto& goal : request.pb.goal_constraints()) {
    if (!IsCartesianGoal(goal)) continue;
    any = true;
    ApplyCartesianGoal(&branch, goal, timeout);
    result = solve(branch);
    if (result.error_code() == ErrorCode::PREEMPTED || request.StopRequested())
      return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
    if (result.success() && EndpointSatisfies(request, result, goal))
      return result;
    result.clear_trajectory();
  }
  if (!any) {
    return Failure(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                   "No Cartesian pose goal alternatives");
  }
  if (!result.error_code()) {
    return Failure(ErrorCode::PLANNING_FAILED,
                   "No Cartesian pose goal was reached");
  }
  return result;
}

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

proto::MotionPlanResponse PlanGoalAlternatives(
    const planner::MotionPlanRequest& request,
    const std::function<
        proto::MotionPlanResponse(const planner::MotionPlanRequest&)>& solve) {
  proto::MotionPlanResponse result;
  bool any = false;
  for (const auto& goal : request.pb.goal_constraints()) {
    auto one = request;
    one.pb.clear_goal_constraints();
    *one.pb.add_goal_constraints() = goal;
    if (IsCartesianGoal(goal)) {
      any = true;
      result = PlanCartesianGoals(one, solve);
    } else {
      any = true;
      one.pb.clear_goal_pose();
      result = PlanJointGoals(one, solve);
    }
    if (result.error_code() == ErrorCode::PREEMPTED || request.StopRequested())
      return Failure(ErrorCode::PREEMPTED, "Goal selection interrupted");
    if (result.success()) return result;
    result.clear_trajectory();
  }
  if (!any) {
    return Failure(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                   "No joint or Cartesian goal alternatives");
  }
  if (!result.error_code()) {
    return Failure(ErrorCode::PLANNING_FAILED, "No goal alternative was reached");
  }
  return result;
}

}  // namespace automanip::constraints
