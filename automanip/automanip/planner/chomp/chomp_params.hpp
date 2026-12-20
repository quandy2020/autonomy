/*
 * Copyright 2026 The Openbot Authors
 *
 * CHOMP parameters (MoveIt chomp_planning.yaml lite).
 */

#pragma once

#include <string>
#include <vector>

namespace automanip {
namespace planner {

/** @brief CHOMP optimizer knobs aligned with MoveIt defaults. */
struct ChompParams {
  int max_iterations = 50;
  int max_iterations_after_collision_free = 5;
  int num_timesteps = 30;
  double learning_rate = 0.01;
  double smoothness_cost_weight = 0.1;
  double smoothness_cost_velocity = 0.0;
  double smoothness_cost_acceleration = 1.0;
  double smoothness_cost_jerk = 0.0;
  double obstacle_cost_weight = 1.0;
  /** Clearance ε for MoveIt getPotential (m). */
  double min_clearance = 0.2;
  double ridge_factor = 0.0;
  double joint_update_limit = 0.1;
  bool use_stochastic_descent = true;
  bool use_pseudo_inverse = false;
  double pseudo_inverse_ridge_factor = 1e-4;
  // Threshold can stop optimization only after full path validation.
  double collision_threshold = 0.07;
  bool filter_mode = false;
  bool filter_update = false;
  double voxel_resolution = 0.05;
  double voxel_padding = 0.25;
  double voxel_margin = 0.4;
  /**
   * Seed trajectory: linear, cubic, quintic-spline or fillTrajectory.
   */
  std::string trajectory_initialization_method = "quintic-spline";
  /** Continue from the last iterate with stronger regularization. */
  bool enable_failure_recovery = false;
  int max_recovery_attempts = 5;
  /** Wall-clock budget (s); 0 = only max_iterations. */
  double planning_time_limit = 6.0;
};

/** @brief Built-in MoveIt-like defaults. */
inline ChompParams DefaultChompParams() { return ChompParams{}; }

/**
 * @brief Parse `chomp_planning.conf` key=value lines.
 * @return true after parsing all parameters. Invalid lines leave params
 * unchanged.
 */
bool LoadChompParamsFile(const std::string& path, ChompParams* params,
                         std::string* error = nullptr);

/**
 * @brief Resolve share conf then load; on failure keep @p params unchanged.
 */
bool LoadChompParamsFromShare(ChompParams* params, std::string* error = nullptr);

}  // namespace planner
}  // namespace automanip
