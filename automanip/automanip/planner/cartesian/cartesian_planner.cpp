// Copyright 2026 The Openbot Authors
#include "automanip/planner/cartesian/cartesian_planner.hpp"

#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <numeric>
#include <unordered_set>
#include <utility>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"

namespace automanip {
namespace planner {
namespace {
using Pose = automsgs::msgs::geometry_msgs::Pose;
using State = automsgs::msgs::sensor_msgs::JointState;
using Clock = std::chrono::steady_clock;

Eigen::Vector3d Translation(const Pose& pose) {
  return {pose.position().x(), pose.position().y(), pose.position().z()};
}

Eigen::Quaterniond Rotation(const Pose& pose) {
  const auto& q = pose.orientation();
  return {q.w(), q.x(), q.y(), q.z()};
}

struct Sample {
  State joints;
  Pose pose;
  double fraction;
};

bool ValidPose(const Pose& pose) {
  const double norm = Rotation(pose).norm();
  return Translation(pose).allFinite() && std::isfinite(norm) && norm > 1e-12;
}

}  // namespace

proto::MotionPlanResponse CartesianPlanner::Plan(
    const MotionPlanRequest& request) {
  const auto start = Clock::now();
  const auto& pb = request.pb;
  const auto& options = pb.cartesian_options();
  proto::MotionPlanResponse result;
  auto fail = [&](ErrorCode code, const std::string& message) {
    result.set_error_code(code);
    result.set_error(message);
    result.clear_trajectory();
    return result;
  };
  if (!request.kinematics || !request.scene) {
    return fail(ErrorCode::INVALID_PLANNING_SCENE,
                "Cartesian path needs FK, IK and a scene");
  }
  for (double value :
       {options.max_step(), options.max_rotation_step(),
        options.jump_threshold(), options.revolute_jump_threshold(),
        options.translational_precision(), options.rotational_precision(),
        options.max_resolution(), options.prismatic_jump_threshold(),
        pb.goal_position_tolerance(), pb.goal_orientation_tolerance(),
        pb.planning_time()}) {
    if (!std::isfinite(value) || value < 0) {
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Invalid Cartesian path option");
    }
  }
  if (options.max_resolution() > 1 ||
      (options.max_resolution() > 0 &&
       options.max_resolution() < std::numeric_limits<double>::epsilon())) {
    return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                "Invalid Cartesian resolution");
  }
  const double linear_precision = options.translational_precision() > 0
                                      ? options.translational_precision()
                                      : 0.001;
  const double angular_precision = options.rotational_precision() > 0
                                       ? options.rotational_precision()
                                       : 0.01;
  const double resolution =
      options.max_resolution() > 0 ? options.max_resolution() : 1e-5;
  const double step = options.max_step() > 0 ? options.max_step() : 0.01;
  const double angle_step =
      options.max_rotation_step() > 0 ? options.max_rotation_step() : 0.05;
  const double budget = pb.planning_time() > 0 ? pb.planning_time() : 5.0;
  const auto remaining = [&] {
    return budget - std::chrono::duration<double>(Clock::now() - start).count();
  };
  const auto& current = pb.start_state();
  std::vector<std::string> names(current.name().begin(), current.name().end());
  if (request.model) names = request.model->GetJointNames(pb.group());
  State initial = GroupPositions(current, names);
  if (names.empty() || initial.position_size() == 0 ||
      std::unordered_set<std::string>(names.begin(), names.end()).size() !=
          names.size() ||
      std::find(names.begin(), names.end(), "") != names.end()) {
    return fail(ErrorCode::INVALID_ROBOT_STATE,
                "Invalid Cartesian start joints");
  }
  if (kinematics::CheckIKState(request, initial) != ErrorCode::SUCCESS) {
    return fail(ErrorCode::INVALID_ROBOT_STATE, "Cartesian start is invalid");
  }
  std::vector<std::string> types(names.size());
  for (size_t i = 0; i < names.size(); ++i) {
    if (request.model) {
      for (const auto& joint : request.model->Joints()) {
        if (joint.name() == names[i]) types[i] = joint.type();
      }
    }
    if ((options.revolute_jump_threshold() > 0 ||
         options.prismatic_jump_threshold() > 0) &&
        types[i] != "continuous" && types[i] != "revolute" &&
        types[i] != "prismatic") {
      return fail(ErrorCode::INVALID_ROBOT_STATE,
                  "Unknown joint type for jump check");
    }
  }
  Pose from;
  if (!request.kinematics->GetPositionFK(initial, &from) || !ValidPose(from)) {
    return fail(ErrorCode::INVALID_ROBOT_STATE, "Cartesian start FK failed");
  }
  Pose final_pose;
  const bool joint_goal =
      !pb.has_goal_pose() && pb.goal_state().position_size() > 0;
  if (joint_goal) {
    const auto goal = GroupPositions(pb.goal_state(), names);
    if (goal.position_size() == 0 ||
        !request.kinematics->GetPositionFK(goal, &final_pose)) {
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Cartesian goal FK failed");
    }
  } else if (pb.has_goal_pose()) {
    final_pose = pb.goal_pose();
  }
  const int segments =
      pb.cartesian_waypoints_size() + (joint_goal || pb.has_goal_pose());
  if (!segments)
    return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                "Missing Cartesian waypoints");

  auto* path = result.mutable_trajectory();
  AddTrajectoryPoint(path, initial, 0.0);
  State alternate;
  std::vector<double> fractions;
  constexpr int kMaxSamples = 100000;
  const auto check_edge = [&](const State& seed, const State& next) {
    double subdivisions = 1;
    for (int j = 0; j < next.position_size(); ++j) {
      const double delta = next.position(j) - seed.position(j);
      const bool linear = types[j] == "prismatic";
      const double limit = linear ? options.prismatic_jump_threshold()
                                  : options.revolute_jump_threshold();
      if (!std::isfinite(delta) || (limit > 0 && std::abs(delta) > limit)) {
        return ErrorCode::INVALID_MOTION_PLAN;
      }
      subdivisions = std::max(
          subdivisions, std::ceil(std::abs(delta) / (linear ? 0.005 : 0.025)));
    }
    if (subdivisions > kMaxSamples) return ErrorCode::INVALID_MOTION_PLAN;
    // Include the midpoint used by the Cartesian precision check even on
    // short edges or when the original subdivision count was odd.
    const int steps = 2 * static_cast<int>(std::ceil(subdivisions / 2));
    State mid = seed;
    for (int k = 1; k < steps; ++k) {
      if (remaining() <= 0) return ErrorCode::TIMED_OUT;
      for (int j = 0; j < mid.position_size(); ++j) {
        mid.set_position(j,
                         seed.position(j) +
                             (next.position(j) - seed.position(j)) * k / steps);
      }
      if (kinematics::CheckIKState(request, mid) != ErrorCode::SUCCESS) {
        return ErrorCode::INVALID_MOTION_PLAN;
      }
    }
    return ErrorCode::SUCCESS;
  };

  // Compare the FK of a joint-space midpoint with the commanded Cartesian
  // midpoint. A curved interval needs an IK solution at the latter.
  const auto refine = [&](auto&& self, const Sample& left, const Sample& right,
                          double width) -> ErrorCode {
    if (remaining() <= 0) return ErrorCode::TIMED_OUT;
    if (path->points_size() > kMaxSamples)
      return ErrorCode::INVALID_MOTION_PLAN;
    State mid = left.joints;
    for (int j = 0; j < mid.position_size(); ++j) {
      mid.set_position(
          j, 0.5 * (left.joints.position(j) + right.joints.position(j)));
    }
    Pose actual;
    if (!request.kinematics->GetPositionFK(mid, &actual) ||
        !ValidPose(actual)) {
      return ErrorCode::INVALID_ROBOT_STATE;
    }
    const Eigen::Vector3d pos =
        0.5 * (Translation(left.pose) + Translation(right.pose));
    const auto rotation = Rotation(left.pose).normalized().slerp(
        0.5, Rotation(right.pose).normalized());
    if ((Translation(actual) - pos).norm() <= linear_precision &&
        Rotation(actual).normalized().angularDistance(rotation) <=
            angular_precision) {
      if (options.jump_threshold() > 0) fractions.push_back(left.fraction);
      AddTrajectoryPoint(path, right.joints, 0.0);
      result.set_cartesian_fraction(right.fraction);
      return ErrorCode::SUCCESS;
    }
    Sample center;
    center.fraction = 0.5 * (left.fraction + right.fraction);
    if (width < resolution || center.fraction <= left.fraction ||
        center.fraction >= right.fraction)
      return ErrorCode::INVALID_MOTION_PLAN;
    SetPose(&center.pose, pos.x(), pos.y(), pos.z(), rotation.x(), rotation.y(),
            rotation.z(), rotation.w());
    auto code = kinematics::SearchValidIK(
        request, center.pose, mid, std::min(remaining(), 0.05), &center.joints,
        [&](const State& candidate) {
          const auto incoming = check_edge(left.joints, candidate);
          return incoming == ErrorCode::SUCCESS
                     ? check_edge(candidate, right.joints)
                     : incoming;
        });
    if (code != ErrorCode::SUCCESS) return code;
    code = self(self, left, center, width * 0.5);
    if (code != ErrorCode::SUCCESS) return code;
    return self(self, center, right, width * 0.5);
  };

  Sample current_sample{std::move(initial), from, 0};
  Sample previous;
  int previous_size = 0;
  double previous_width = 0;
  for (int segment = 0; segment < segments; ++segment) {
    const auto& target = segment < pb.cartesian_waypoints_size()
                             ? pb.cartesian_waypoints(segment)
                             : final_pose;
    if (!ValidPose(target))
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Invalid Cartesian pose");
    const auto origin = Translation(from);
    const Eigen::Vector3d offset = Translation(target) - origin;
    const auto a = Rotation(from).normalized();
    const auto b = Rotation(target).normalized();
    const double count =
        1 + std::floor(std::max(offset.norm() / step,
                                a.angularDistance(b) / angle_step));
    if (!std::isfinite(count) ||
        count > kMaxSamples - (path->points_size() - 1)) {
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Cartesian sample budget exceeded");
    }
    for (int i = 1; i <= static_cast<int>(count); ++i) {
      const double t = i / count;
      const Eigen::Vector3d position = origin + t * offset;
      const auto q = a.slerp(t, b);
      Pose pose;
      SetPose(&pose, position.x(), position.y(), position.z(), q.x(), q.y(),
              q.z(), q.w());
      auto& seed = current_sample.joints;
      State next, next_alternate;
      const auto solve = [&] {
        return kinematics::SearchValidIK(
            request, pose, seed, std::min(remaining(), 0.05), &next,
            [&](const State& candidate) { return check_edge(seed, candidate); },
            &next_alternate);
      };
      auto code = solve();
      const bool blocked = code == ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION ||
                           code == ErrorCode::INVALID_MOTION_PLAN ||
                           code == ErrorCode::GOAL_IN_COLLISION ||
                           code == ErrorCode::GOAL_VIOLATES_PATH_CONSTRAINTS;
      if (blocked && alternate.position_size() && remaining() > 0) {
        // Both predecessors passed the same incoming edge checks. Recheck
        // the outgoing edge using the alternate as the solver seed.
        seed.Swap(&alternate);
        code = solve();
        if (code == ErrorCode::SUCCESS) {
          // The old predecessor may have its own inserted midpoints.
          while (path->points_size() > previous_size)
            path->mutable_points()->RemoveLast();
          if (options.jump_threshold() > 0) fractions.resize(previous_size - 1);
          result.set_cartesian_fraction(previous.fraction);
          code = refine(refine, previous, current_sample, previous_width);
        }
      }
      if (code != ErrorCode::SUCCESS) {
        return fail(code, "Cartesian waypoint " + std::to_string(segment) +
                              ", sample " + std::to_string(i) + ": " +
                              ErrorCodeName(code));
      }
      if (remaining() <= 0) {
        return fail(ErrorCode::TIMED_OUT,
                    "Cartesian planning deadline exceeded");
      }
      previous_size = path->points_size();
      previous_width = 1.0 / count;
      previous = std::move(current_sample);
      current_sample = {std::move(next), std::move(pose),
                        (segment + t) / segments};
      code = refine(refine, previous, current_sample, previous_width);
      if (code != ErrorCode::SUCCESS) {
        return fail(code, "Cartesian interval refinement failed at waypoint " +
                              std::to_string(segment));
      }
      alternate = std::move(next_alternate);
    }
    from = target;
  }
  if (options.jump_threshold() > 0) {
    // Backtracking can change the preceding edge after it was first added.
    std::vector<double> distances;
    distances.reserve(fractions.size());
    for (int i = 1; i < path->points_size(); ++i) {
      const auto& prev = path->points(i - 1);
      const auto& point = path->points(i);
      // Each supported active joint contributes its scalar travel. Continuous
      // joints were unwrapped against the previous state during IK.
      double distance = 0;
      for (int j = 0; j < point.positions_size(); ++j) {
        distance += std::abs(point.positions(j) - prev.positions(j));
      }
      distances.push_back(distance);
    }
    const double mean =
        std::accumulate(distances.begin(), distances.end(), 0.0) /
        distances.size();
    for (size_t i = 0; i < distances.size(); ++i) {
      if (distances[i] > options.jump_threshold() * mean) {
        result.set_cartesian_fraction(fractions[i]);
        return fail(ErrorCode::INVALID_MOTION_PLAN,
                    "Relative Cartesian joint jump");
      }
    }
  }
  if (remaining() <= 0) {
    return fail(ErrorCode::TIMED_OUT, "Cartesian planning deadline exceeded");
  }
  result.set_success(true);
  result.set_error_code(ErrorCode::SUCCESS);
  return result;
}

}  // namespace planner
}  // namespace automanip
