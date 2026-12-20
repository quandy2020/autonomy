/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/planner/chomp/chomp_params.hpp"

#include "automanip/planner/optimizer_config.hpp"

namespace automanip::planner {

bool LoadChompParamsFile(const std::string& path, ChompParams* params,
                         std::string* error) {
  const auto apply = [&](const std::string& key, const std::string& value,
                         ChompParams* p) {
    using optimizer_config::Parse;
    if (key == "max_iterations") return Parse(value, &p->max_iterations);
    if (key == "max_iterations_after_collision_free")
      return Parse(value, &p->max_iterations_after_collision_free);
    if (key == "num_timesteps") return Parse(value, &p->num_timesteps);
    if (key == "learning_rate") return Parse(value, &p->learning_rate);
    if (key == "smoothness_cost_weight")
      return Parse(value, &p->smoothness_cost_weight);
    if (key == "smoothness_cost_velocity")
      return Parse(value, &p->smoothness_cost_velocity);
    if (key == "smoothness_cost_acceleration")
      return Parse(value, &p->smoothness_cost_acceleration);
    if (key == "smoothness_cost_jerk")
      return Parse(value, &p->smoothness_cost_jerk);
    if (key == "obstacle_cost_weight")
      return Parse(value, &p->obstacle_cost_weight);
    if (key == "min_clearance" || key == "collision_clearance")
      return Parse(value, &p->min_clearance);
    if (key == "ridge_factor") return Parse(value, &p->ridge_factor);
    if (key == "joint_update_limit")
      return Parse(value, &p->joint_update_limit);
    if (key == "use_stochastic_descent")
      return Parse(value, &p->use_stochastic_descent);
    if (key == "use_pseudo_inverse")
      return Parse(value, &p->use_pseudo_inverse);
    if (key == "pseudo_inverse_ridge_factor")
      return Parse(value, &p->pseudo_inverse_ridge_factor);
    if (key == "filter_mode") return Parse(value, &p->filter_mode);
    if (key == "collision_threshold")
      return Parse(value, &p->collision_threshold);
    if (key == "filter_update") return Parse(value, &p->filter_update);
    if (key == "voxel_resolution") return Parse(value, &p->voxel_resolution);
    if (key == "voxel_padding") return Parse(value, &p->voxel_padding);
    if (key == "voxel_margin") return Parse(value, &p->voxel_margin);
    if (key == "trajectory_initialization_method") {
      p->trajectory_initialization_method = value;
      return !value.empty();
    }
    if (key == "enable_failure_recovery")
      return Parse(value, &p->enable_failure_recovery);
    if (key == "max_recovery_attempts")
      return Parse(value, &p->max_recovery_attempts);
    if (key == "planning_time_limit")
      return Parse(value, &p->planning_time_limit);
    return false;
  };
  return optimizer_config::Load(path, params, error, apply);
}

bool LoadChompParamsFromShare(ChompParams* params, std::string* error) {
  const auto path = optimizer_config::Find("chomp_planning.conf", error);
  return !path.empty() && LoadChompParamsFile(path, params, error);
}

}  // namespace automanip::planner
