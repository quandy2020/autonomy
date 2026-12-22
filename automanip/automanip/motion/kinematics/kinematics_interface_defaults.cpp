/*
 * Copyright 2026 The Openbot Authors
 */

#include <Eigen/Geometry>
#include <algorithm>
#include <unordered_set>
#include <chrono>
#include <cmath>
#include <limits>
#include <random>
#include <utility>
#include <vector>

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace common {

using JointState = automsgs::msgs::sensor_msgs::JointState;
using Pose = automsgs::msgs::geometry_msgs::Pose;

bool KinematicsInterface::GetJacobian(const JointState& joints,
                                      Eigen::MatrixXd* jacobian) const {
  const int n = joints.position_size();
  if (!jacobian || !n || (joints.name_size() && joints.name_size() != n))
    return false;
  std::unordered_set<std::string> names;
  for (const auto& name : joints.name()) {
    if (name.empty() || !names.insert(name).second) return false;
  }
  for (double q : joints.position()) {
    if (!std::isfinite(q)) return false;
  }
  auto sample = [&](const JointState& state, Eigen::Vector3d& p,
                    Eigen::Quaterniond& r) {
    Pose pose;
    if (!GetPositionFK(state, &pose)) return false;
    const auto& xyz = pose.position();
    const auto& q = pose.orientation();
    p = Eigen::Vector3d(xyz.x(), xyz.y(), xyz.z());
    r = Eigen::Quaterniond(q.w(), q.x(), q.y(), q.z());
    const double norm = r.norm();
    if (!p.allFinite() || !std::isfinite(norm) || norm <= 1e-12) return false;
    r.normalize();
    return true;
  };
  constexpr double step = 1e-5;
  Eigen::MatrixXd result(6, n);
  JointState probe = joints;
  for (int i = 0; i < n; ++i) {
    Eigen::Vector3d plus, minus;
    Eigen::Quaterniond high, low;
    probe.set_position(i, joints.position(i) + step);
    if (!sample(probe, plus, high)) return false;
    probe.set_position(i, joints.position(i) - step);
    if (!sample(probe, minus, low)) return false;
    probe.set_position(i, joints.position(i));
    const Eigen::AngleAxisd delta(high * low.conjugate());
    result.col(i).head<3>() = (plus - minus) / (2 * step);
    result.col(i).tail<3>() = delta.axis() * (delta.angle() / (2 * step));
  }
  if (!result.allFinite()) return false;
  jacobian->swap(result);
  return true;
}

ErrorCode KinematicsInterface::SearchPositionIK(
    const Pose& tip_pose, const JointState& seed,
    const InverseKinematicsOptions& options, JointState* solution) const {
  return SearchPositionIK(tip_pose, seed, options, solution, {});
}

ErrorCode KinematicsInterface::SearchPositionIK(
    const Pose& tip_pose, const JointState& seed,
    const InverseKinematicsOptions& options, JointState* solution,
    const SolutionValidator& validate, const SolutionPreference& prefer,
    JointState* alternate, std::vector<JointState>* alternatives) const {
  if ((alternate && alternate == solution) ||
      ((alternate || alternatives) && !prefer)) {
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  }
  if (!solution || seed.position_size() == 0 ||
      (seed.name_size() && seed.name_size() != seed.position_size()) ||
      !std::all_of(seed.position().begin(), seed.position().end(),
                   [](double q) { return std::isfinite(q); })) {
    return ErrorCode::INVALID_ROBOT_STATE;
  }
  const int bounds = options.consistency_limits_size();
  if ((bounds && bounds != seed.position_size()) ||
      !std::isfinite(options.timeout()) || options.timeout() < 0 ||
      !std::all_of(options.consistency_limits().begin(),
                   options.consistency_limits().end(), [](double limit) {
                     return std::isfinite(limit) && limit >= 0;
                   })) {
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  }

  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  const double budget = options.timeout() > 0 ? options.timeout() : 0.05;
  const auto remaining = [&] {
    return budget - std::chrono::duration<double>(Clock::now() - start).count();
  };
  const int attempts = std::max(1, options.max_attempts());
  InverseKinematicsOptions single = options;
  single.set_max_attempts(1);
  // Consistency is relative to the original seed, not a randomized restart.
  single.clear_consistency_limits();
  const std::vector<std::string> names(seed.name().begin(), seed.name().end());
  std::mt19937 rng(42);
  std::uniform_real_distribution<double> noise(-1.0, 1.0);
  ErrorCode rejection = ErrorCode::ERROR_CODE_UNSPECIFIED;
  ErrorCode last = ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
  const auto valid_positions = [&](const JointState& state) {
    return state.position_size() == seed.position_size() &&
           std::all_of(state.position().begin(), state.position().end(),
                       [](double q) { return std::isfinite(q); });
  };
  JointState best_approx = seed;
  double best_error = std::numeric_limits<double>::infinity();
  const auto consider_approx = [&](const JointState& state) {
    if (!options.return_approximate_solution() || !valid_positions(state))
      return;
    Pose actual;
    if (!GetPositionFK(state, &actual)) return;
    const Eigen::Vector3d dp(actual.position().x() - tip_pose.position().x(),
                             actual.position().y() - tip_pose.position().y(),
                             actual.position().z() - tip_pose.position().z());
    const Eigen::Quaterniond a(actual.orientation().w(), actual.orientation().x(),
                               actual.orientation().y(), actual.orientation().z());
    const Eigen::Quaterniond b(tip_pose.orientation().w(),
                               tip_pose.orientation().x(),
                               tip_pose.orientation().y(),
                               tip_pose.orientation().z());
    if (a.norm() < 1e-12 || b.norm() < 1e-12) return;
    const double error =
        dp.norm() + a.normalized().angularDistance(b.normalized());
    if (error < best_error) {
      best_error = error;
      best_approx = state;
    }
  };
  consider_approx(seed);
  // Bound both storage and preference comparisons for high attempt counts.
  const std::size_t capacity = alternatives ? 17 : (alternate ? 2 : 1);
  std::vector<JointState> ranked;
  for (int attempt = 0; attempt < attempts; ++attempt) {
    JointState initial = seed;
    if (attempt > 0) {
      for (int i = 0; i < seed.position_size(); ++i) {
        const double radius =
            bounds ? std::min(0.2, options.consistency_limits(i)) : 0.2;
        initial.set_position(i, seed.position(i) + radius * noise(rng));
      }
    }
    const double left = remaining();
    if (left <= 0) break;
    single.set_timeout(left / (attempts - attempt));
    JointState candidate;
    last = GetPositionIK(tip_pose, initial, single, &candidate);
    if (remaining() <= 0) break;
    if (last != ErrorCode::SUCCESS) {
      consider_approx(valid_positions(candidate) ? candidate : initial);
      continue;
    }
    if (!names.empty()) candidate = GroupPositions(candidate, names);
    if (!valid_positions(candidate)) {
      rejection = ErrorCode::INVALID_ROBOT_STATE;
      continue;
    }
    consider_approx(candidate);
    const auto code = validate ? validate(&candidate) : ErrorCode::SUCCESS;
    if (remaining() <= 0) break;
    if (code != ErrorCode::SUCCESS) {
      rejection = code;
      continue;
    }
    // The validator may have modified the positions before ranking.
    if (validate && !valid_positions(candidate)) {
      rejection = ErrorCode::INVALID_ROBOT_STATE;
      continue;
    }
    bool consistent = true;
    for (int i = 0; i < bounds; ++i) {
      if (std::abs(candidate.position(i) - seed.position(i)) >
          options.consistency_limits(i)) {
        consistent = false;
        break;
      }
    }
    if (!consistent) {
      rejection = ErrorCode::NO_INVERSE_KINEMATICS_SOLUTION;
      continue;
    }
    const auto duplicate = [&](const JointState& accepted) {
      for (int j = 0; j < candidate.position_size(); ++j) {
        if (std::abs(accepted.position(j) - candidate.position(j)) > 1e-9)
          return false;
      }
      return true;
    };
    if (std::any_of(ranked.begin(), ranked.end(), duplicate)) continue;
    auto place = ranked.begin();
    while (place != ranked.end() && remaining() > 0 &&
           !prefer(candidate, *place))
      ++place;
    if (remaining() <= 0) break;
    if (place == ranked.end() && ranked.size() == capacity) continue;
    ranked.insert(place, std::move(candidate));
    if (ranked.size() > capacity) ranked.pop_back();
    if (!prefer) break;
  }
  if (!ranked.empty()) {
    solution->Swap(&ranked.front());
    if (alternate) {
      if (ranked.size() > 1)
        *alternate = ranked[1];
      else
        alternate->Clear();
    }
    if (alternatives) {
      ranked.erase(ranked.begin());
      alternatives->swap(ranked);
    }
    return ErrorCode::SUCCESS;
  }
  if (options.return_approximate_solution() &&
      std::isfinite(best_error)) {
    *solution = best_approx;
    return ErrorCode::SUCCESS;
  }
  if (remaining() <= 0) return ErrorCode::TIMED_OUT;
  return rejection == ErrorCode::ERROR_CODE_UNSPECIFIED ? last : rejection;
}

}  // namespace common
}  // namespace automanip
