/*
 * Copyright 2026 The Openbot Authors
 *
 * Plan → adapters pipeline (MoveIt planning_pipeline analogue).
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "automanip/common/planner_interface.hpp"
#include "automanip/pipeline/planning_request_adapter.hpp"
#include "automanip/proto/manipulation_options.pb.h"

namespace automanip {
namespace planner {

/**
 * @brief Runs request adapters then the configured planner (and post-adapters).
 *
 * Mirrors MoveIt's planning_pipeline: adapters may modify the request or
 * validate / densify / time-parameterize the response.
 */
class PlanningPipeline {
 public:
  PlanningPipeline() = default;

  /**
   * @brief Load pipeline options and default adapters from proto.
   * @param[in] options Manipulation module options.
   * @return true if configured successfully.
   */
  bool Init(const proto::ManipulationOptions& options);

  /**
   * @brief Plan through adapters + planner.
   * @param[in] request Motion plan request.
   * @return Timed, validated result, or a failure without an executable path.
   */
  ::automanip::proto::MotionPlanResponse Plan(
      const planner::MotionPlanRequest& request);

  /**
   * @brief Replace the active planner instance.
   * @param[in] planner Planner plugin (may be null until set).
   */
  void SetPlanner(common::PlannerInterface::SharedPtr planner);

  /** @brief Planner used by Plan(), or nullptr. */
  common::PlannerInterface::SharedPtr GetPlanner() const { return planner_; }

  void SetId(std::string id) { id_ = std::move(id); }
  const std::string& Id() const { return id_; }

  /**
   * @brief Append a request / response adapter.
   * @param[in] adapter Adapter to run in registration order.
   */
  void AddAdapter(std::shared_ptr<PlanningRequestAdapter> adapter);

  /** @brief Remove all registered adapters. */
  void ClearAdapters();

 private:
  proto::ManipulationOptions options_;
  std::string id_ = "manipulation";
  common::PlannerInterface::SharedPtr planner_;
  std::vector<std::shared_ptr<PlanningRequestAdapter>> adapters_;
};

}  // namespace planner
}  // namespace automanip
