/*
 * Copyright 2026 The Openbot Authors
 *
 * CHOMP-style covariant gradient trajectory optimizer (industrial-lite).
 */

#include "automanip/planner/chomp/chomp_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <utility>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/planner/chomp/chomp_params.hpp"
#include "automanip/utils/trajectory_optimize.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/planning_scene.hpp"

namespace automanip {
namespace planner {

bool ChompPlanner::Init(const std::string& planner_id) {
  planner_id_ = planner_id;
  return true;
}

::automanip::proto::MotionPlanResponse ChompPlanner::Plan(const MotionPlanRequest& request) {
  ::automanip::proto::MotionPlanResponse response;
  if (GetJointStateDegreesOfFreedom(request.pb.start_state()) !=
          GetJointStateDegreesOfFreedom(request.pb.goal_state()) ||
      request.pb.start_state().position_size() == 0) {
    response.set_error_code(ErrorCode::INVALID_ROBOT_STATE);
    response.set_error("CHOMP DOF mismatch");
    return response;
  }
  ChompParams params = DefaultChompParams();
  LoadChompParamsFromShare(&params);
  const double requested = request.pb.planning_time();
  if (!std::isfinite(requested) || requested < 0) {
    response.set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
    response.set_error("Invalid planning time");
    return response;
  }
  const double budget = requested > 0 && params.planning_time_limit > 0
                            ? std::min(requested, params.planning_time_limit)
                            : std::max(requested, params.planning_time_limit);
  const auto started = std::chrono::steady_clock::now();
  for (int recovery = 0;; ++recovery) {
    auto seed = trajopt::InterpolateSeedTrajectory(
        request, params.num_timesteps, params.trajectory_initialization_method);
    if (recovery > 0) {
      std::mt19937 rng(42 + recovery * 17);
      seed = trajopt::PerturbSeed(seed, &rng);
    }
    if (budget > 0) {
      params.planning_time_limit = budget - std::chrono::duration<double>(
          std::chrono::steady_clock::now() - started).count();
      if (params.planning_time_limit <= 0) {
        response.set_error_code(ErrorCode::TIMED_OUT);
        response.set_error("CHOMP planning deadline exceeded");
        return response;
      }
    }
    auto path = trajopt::ChompOptimize(request, std::move(seed), params);
    if (trajopt::IsOptimizationPathValid(request, path)) {
      response.mutable_trajectory()->Swap(&path);
      break;
    }
    if (!params.enable_failure_recovery || recovery >= params.max_recovery_attempts) {
      response.set_error_code(ErrorCode::PLANNING_FAILED);
      response.set_error("CHOMP found no feasible trajectory");
      return response;
    }
  }
  response.set_success(true);
  response.set_error_code(ErrorCode::SUCCESS);
  return response;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(ChompPlanner, common::PlannerInterface);

}  // namespace planner
}  // namespace automanip
