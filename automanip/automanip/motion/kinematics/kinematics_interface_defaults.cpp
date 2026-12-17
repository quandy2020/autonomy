/*
 * Copyright 2026 The Openbot Authors
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <vector>

#include "automanip/common/kinematics_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace common {

using JointState = automsgs::msgs::sensor_msgs::JointState;
using Pose = automsgs::msgs::geometry_msgs::Pose;

ErrorCode KinematicsInterface::SearchPositionIK(
    const Pose& tip_pose, const JointState& seed,
    const InverseKinematicsOptions& options, JointState* solution) const {
  return SearchPositionIK(tip_pose, seed, options, solution, {});
}

ErrorCode KinematicsInterface::SearchPositionIK(
    const Pose& tip_pose, const JointState& seed,
    const InverseKinematicsOptions& options, JointState* solution,
    const SolutionValidator& validate, const SolutionPreference& prefer,
    JointState* alternate) const {
  if (alternate && (alternate == solution || !prefer)) {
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
  JointState best, second;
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
    if (last != ErrorCode::SUCCESS) continue;
    if (!names.empty()) candidate = GroupPositions(candidate, names);
    if (!valid_positions(candidate)) {
      rejection = ErrorCode::INVALID_ROBOT_STATE;
      continue;
    }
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
    if (best.position_size() &&
        std::equal(candidate.position().begin(), candidate.position().end(),
                   best.position().begin())) {
      continue;
    }
    const bool replace = !best.position_size() || prefer(candidate, best);
    const bool backup = alternate && !replace &&
                        (!second.position_size() || prefer(candidate, second));
    if (remaining() <= 0) break;
    if (replace) {
      if (alternate) second.Swap(&best);
      best.Swap(&candidate);
    } else if (backup) {
      second.Swap(&candidate);
    }
    if (!prefer) break;
  }
  if (best.position_size()) {
    solution->Swap(&best);
    if (alternate) alternate->Swap(&second);
    return ErrorCode::SUCCESS;
  }
  if (remaining() <= 0) return ErrorCode::TIMED_OUT;
  return rejection == ErrorCode::ERROR_CODE_UNSPECIFIED ? last : rejection;
}

}  // namespace common
}  // namespace automanip
