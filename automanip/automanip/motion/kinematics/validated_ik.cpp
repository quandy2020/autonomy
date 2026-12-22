// Copyright 2026 The Openbot Authors
#include "automanip/motion/kinematics/validated_ik.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <tuple>
#include <unordered_set>
#include <vector>

#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace kinematics {
namespace {
using State = automsgs::msgs::sensor_msgs::JointState;
using Pose = automsgs::msgs::geometry_msgs::Pose;

Eigen::Quaterniond Rotation(const Pose& pose) {
  const auto& q = pose.orientation();
  return {q.w(), q.x(), q.y(), q.z()};
}

Eigen::Vector3d Position(const Pose& pose) {
  return {pose.position().x(), pose.position().y(), pose.position().z()};
}

bool ValidPose(const Pose& pose) {
  const double norm = Rotation(pose).norm();
  return Position(pose).allFinite() && std::isfinite(norm) && norm > 1e-12;
}

// Compare travel in seconds so prismatic and revolute joints are comparable.
// A common velocity scaling factor leaves the ordering unchanged.
auto TravelCost(const planner::MotionPlanRequest& request, const State& seed,
                const State& state) {
  double longest = 0;
  double total = 0;
  double margin = 0.5;
  for (int i = 0; i < state.position_size(); ++i) {
    const auto* limits =
        request.model ? request.model->GetJointLimits(state.name(i)) : nullptr;
    double speed = request.pb.max_velocity();
    if (!(speed > 0) || !std::isfinite(speed)) speed = 1.0;
    if (limits && limits->max_velocity() > 0) {
      speed = std::min(speed, limits->max_velocity());
    }
    const double time = std::abs(state.position(i) - seed.position(i)) / speed;
    longest = std::max(longest, time);
    total = std::hypot(total, time);
    if (limits && limits->has_position_limits()) {
      const double low = limits->min_position();
      const double high = limits->max_position();
      if (high > low) {
        const double gap =
            std::min(state.position(i) - low, high - state.position(i));
        margin = std::min(margin, gap / (high - low));
      }
    }
  }
  return std::make_tuple(longest, total, -margin);
}
}  // namespace

bool PoseWithinTolerance(const planner::MotionPlanRequest& request,
                         const Pose& actual, const Pose& target) {
  const double linear = request.pb.goal_position_tolerance();
  const double angular = request.pb.goal_orientation_tolerance();
  if (!ValidPose(actual) || !ValidPose(target) || !std::isfinite(linear) ||
      !std::isfinite(angular) || linear < 0 || angular < 0)
    return false;
  return (Position(actual) - Position(target)).norm() <=
             (linear > 0 ? linear : 0.001) &&
         Rotation(actual).normalized().angularDistance(
             Rotation(target).normalized()) <= (angular > 0 ? angular : 0.01);
}

ErrorCode CheckIKState(const planner::MotionPlanRequest& request,
                       const State& state) {
  if (state.position_size() == 0 ||
      state.name_size() != state.position_size()) {
    return ErrorCode::INVALID_ROBOT_STATE;
  }
  for (int i = 0; i < state.position_size(); ++i) {
    const double q = state.position(i);
    if (!std::isfinite(q)) return ErrorCode::INVALID_ROBOT_STATE;
    if (!request.model) continue;
    const auto* limits = request.model->GetJointLimits(state.name(i));
    if (limits && limits->has_position_limits() &&
        (q < limits->min_position() || q > limits->max_position())) {
      return ErrorCode::INVALID_ROBOT_STATE;
    }
  }
  if (!constraints::SatisfiesJointConstraints(request, state) ||
      !constraints::SatisfiesCartesianConstraints(request, state)) {
    return ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS;
  }
  if (request.check_collisions && request.scene &&
      !request.scene->IsStateValid(state)) {
    return ErrorCode::GOAL_IN_COLLISION;
  }
  return ErrorCode::SUCCESS;
}

ErrorCode SearchValidIK(
    const planner::MotionPlanRequest& request, const Pose& target,
    const State& seed, double timeout_seconds, State* solution,
    const std::function<ErrorCode(const State&)>& check_edge, State* alternate,
    std::vector<State>* alternatives) {
  if (!request.kinematics || !solution) {
    return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
  }
  if (!ValidPose(target)) return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  if (!(timeout_seconds > 0)) return ErrorCode::TIMED_OUT;
  std::vector<std::string> names(seed.name().begin(), seed.name().end());
  if (request.model) names = request.model->GetJointNames(request.pb.group());
  if (names.empty() ||
      std::find(names.begin(), names.end(), "") != names.end() ||
      std::unordered_set<std::string>(names.begin(), names.end()).size() !=
          names.size()) {
    return ErrorCode::INVALID_ROBOT_STATE;
  }
  State reference = seed;
  if (!seed.name_size() &&
      seed.position_size() == static_cast<int>(names.size())) {
    for (const auto& name : names) reference.add_name(name);
  } else {
    reference = GroupPositions(seed, names);
  }
  if (!reference.position_size()) return ErrorCode::INVALID_ROBOT_STATE;
  std::unordered_set<std::string> continuous;
  if (request.model) {
    for (const auto& joint : request.model->Joints()) {
      if (joint.type() == "continuous") continuous.insert(joint.name());
    }
  }
  const auto& pb = request.pb;
  if (!std::isfinite(pb.goal_position_tolerance()) ||
      !std::isfinite(pb.goal_orientation_tolerance()) ||
      pb.goal_position_tolerance() < 0 || pb.goal_orientation_tolerance() < 0) {
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  }
  const auto rotation = Rotation(target).normalized();
  Pose normalized = target;
  auto* q = normalized.mutable_orientation();
  q->set_w(rotation.w());
  q->set_x(rotation.x());
  q->set_y(rotation.y());
  q->set_z(rotation.z());
  common::InverseKinematicsOptions options;
  options.set_timeout(timeout_seconds);
  options.set_max_attempts(std::max(1, pb.max_attempts()));
  return request.kinematics->SearchPositionIK(
      normalized, reference, options, solution,
      [&](State* candidate) {
        for (int j = 0; j < candidate->position_size(); ++j) {
          if (!continuous.count(candidate->name(j))) continue;
          const double original = reference.position(j);
          candidate->set_position(
              j, original + std::remainder(candidate->position(j) - original,
                                           2.0 * std::acos(-1.0)));
        }
        const auto valid = CheckIKState(request, *candidate);
        if (valid != ErrorCode::SUCCESS) return valid;
        Pose reached;
        if (!request.kinematics->GetPositionFK(*candidate, &reached) ||
            !PoseWithinTolerance(request, reached, target)) {
          return ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
        }
        return check_edge ? check_edge(*candidate) : ErrorCode::SUCCESS;
      },
      [&](const State& candidate, const State& best) {
        const auto cost = TravelCost(request, reference, candidate);
        const auto previous = TravelCost(request, reference, best);
        if (cost != previous || !request.scene) return cost < previous;
        const auto a = request.scene->DistanceRobotWorld(candidate);
        const auto b = request.scene->DistanceRobotWorld(best);
        return !a.collision() && !b.collision() &&
               std::isfinite(a.distance()) && std::isfinite(b.distance()) &&
               a.distance() > b.distance();
      },
      alternate, alternatives);
}

}  // namespace kinematics
}  // namespace automanip
