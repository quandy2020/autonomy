/*
 * Copyright 2026 The Openbot Authors
 *
 * STOMP parameters (MoveIt stomp planning yaml lite).
 */

#pragma once

#include <string>
#include <vector>

namespace automanip {
namespace planner {

/** @brief STOMP optimizer knobs. */
struct StompParams {
  int num_iterations = 10;
  int num_iterations_after_valid = 2;
  int num_timesteps = 20;
  int num_rollouts = 10;
  // Total fresh and retained paths per iteration. Equal counts disable reuse.
  int max_rollouts = 20;
  double noise_stddev = 0.1;
  // Optional standard deviations in planning group order.
  std::vector<double> noise_stddev_per_joint;
  double delta_t = 1.0;
  double min_clearance = 0.0;
  double constraint_penalty = 10.0;
  double collision_penalty = 10.0;
  double control_cost_weight = 0.1;
  double exponentiated_cost_sensitivity = 10.0;
  double planning_time_limit = 5.0;  // s; 0 = iterations only
  /** Restart from the original seed with fresh correlated rollouts. */
  bool enable_failure_recovery = true;
  int max_recovery_attempts = 2;
};

inline StompParams DefaultStompParams() { return StompParams{}; }

bool LoadStompParamsFile(const std::string& path, StompParams* params,
                         std::string* error = nullptr);

bool LoadStompParamsFromShare(StompParams* params, std::string* error = nullptr);

}  // namespace planner
}  // namespace automanip
