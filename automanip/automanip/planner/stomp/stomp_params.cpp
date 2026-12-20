/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/planner/stomp/stomp_params.hpp"

#include "automanip/planner/optimizer_config.hpp"

namespace automanip::planner {

bool LoadStompParamsFile(const std::string& path, StompParams* params,
                         std::string* error) {
  bool explicit_capacity = false;
  const auto apply = [&](const std::string& key, const std::string& value,
                         StompParams* p) {
    using optimizer_config::Parse;
    if (key == "max_rollouts") explicit_capacity = true;
    if (key == "num_iterations") return Parse(value, &p->num_iterations);
    if (key == "num_iterations_after_valid" ||
        key == "num_iterations_after_valid_solution")
      return Parse(value, &p->num_iterations_after_valid);
    if (key == "num_timesteps") return Parse(value, &p->num_timesteps);
    if (key == "num_rollouts") return Parse(value, &p->num_rollouts);
    if (key == "max_rollouts") return Parse(value, &p->max_rollouts);
    if (key == "noise_stddev") return Parse(value, &p->noise_stddev);
    if (key == "noise_stddev_per_joint")
      return Parse(value, &p->noise_stddev_per_joint);
    if (key == "delta_t") return Parse(value, &p->delta_t);
    if (key == "min_clearance") return Parse(value, &p->min_clearance);
    if (key == "constraint_penalty")
      return Parse(value, &p->constraint_penalty);
    if (key == "collision_penalty") return Parse(value, &p->collision_penalty);
    if (key == "control_cost_weight")
      return Parse(value, &p->control_cost_weight);
    if (key == "exponentiated_cost_sensitivity")
      return Parse(value, &p->exponentiated_cost_sensitivity);
    if (key == "planning_time_limit")
      return Parse(value, &p->planning_time_limit);
    if (key == "enable_failure_recovery")
      return Parse(value, &p->enable_failure_recovery);
    if (key == "max_recovery_attempts")
      return Parse(value, &p->max_recovery_attempts);
    return false;
  };
  if (!optimizer_config::Load(path, params, error, apply)) return false;
  if (!explicit_capacity && params->num_rollouts > params->max_rollouts)
    params->max_rollouts = params->num_rollouts;
  return true;
}

bool LoadStompParamsFromShare(StompParams* params, std::string* error) {
  const auto path = optimizer_config::Find("stomp_planning.conf", error);
  return !path.empty() && LoadStompParamsFile(path, params, error);
}

}  // namespace automanip::planner
