/*
 * Copyright 2026 The Openbot Authors
 *
 * Load OmplPlannerConfig table from text (MoveIt ompl_planning.yaml lite).
 */

#pragma once

#include <string>
#include <vector>

namespace automanip {
namespace planner {

/** @brief One named OMPL planner configuration (MoveIt PlannerConfiguration). */
struct OmplPlannerConfig {
  std::string name;          // e.g. "arm[RRTConnect]"
  std::string planner_id;    // RRTConnect / RRTstar / …
  double planning_time = 1.0;
  int max_attempts = 3;
  /** @brief GoalState / ConstrainedGoalRegion threshold (joint rad). */
  double goal_joint_tolerance = 1e-3;
  /** @brief Longest valid segment fraction for SI (MoveIt longest_valid_segment). */
  double longest_valid_segment_fraction = 0.01;
  // Integral penalty per unit joint-space length inside clearance_distance.
  double clearance_weight = 0;
  double clearance_distance = 0.1;
  // Optional absolute path for a single LazyPRM or LazyPRMstar query stream.
  std::string roadmap_path = {};
};

/** @brief Locate a deployment override or the installed package config. */
std::string OmplConfigPath();

/** @brief Empty for unknown IDs. Never silently substitute a different
 * algorithm. */
std::string CanonicalOmplPlanner(const std::string& id);
bool ValidOmplConfig(const OmplPlannerConfig& config);

/** @brief Bounded quadratic proximity cost per unit path length. */
double ClearancePenalty(double distance, double threshold);

/**
 * @brief Parse `ompl_planning.conf` lines: name planner_id time attempts.
 * @return true if at least one config parsed (empty file → false).
 */
bool LoadOmplPlannerConfigsFile(const std::string& path,
                                std::vector<OmplPlannerConfig>* configs,
                                std::string* error = nullptr);

/** @brief Built-in defaults matching conf/ompl_planning.conf. */
std::vector<OmplPlannerConfig> DefaultOmplPlannerConfigs();

}  // namespace planner
}  // namespace automanip
