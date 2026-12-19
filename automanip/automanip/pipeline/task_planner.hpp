// Copyright 2026 The Openbot Authors
#pragma once

#include <cstddef>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "automanip/model/error_codes.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"

namespace automanip {
namespace planner {

// Alternatives can represent different planners, grasps or approach goals.
// Only the first stage may specify a start. Later stages inherit the preceding
// endpoint. An ID-only attachment preserves the world geometry and grasp pose.
// Explicit attachment geometry is expressed in the parent link frame.
struct TaskStage {
  std::vector<MotionPlanRequest> alternatives;
  std::vector<automsgs::msgs::moveit_msgs::AttachedCollisionObject> attach;
  std::vector<std::string> detach;
  // If set, verify the actual FK result before changing the scene.
  std::string goal_link;
  // When set, check the single released object's primary pose in world
  // coordinates.
  std::optional<automsgs::msgs::geometry_msgs::Pose> release_pose;
  // Bind alternatives to the same candidate in an earlier stage.
  std::optional<std::size_t> match_stage;
  // Extra permissions expire after the stage's attachment changes.
  std::vector<std::pair<std::string, std::string>> temporary_contacts;
};

struct TaskPlan {
  ErrorCode code = ErrorCode::PLANNING_FAILED;
  std::string error;
  std::vector<proto::MotionPlanResponse> stages;
  std::vector<std::size_t> choices;
  double duration = 0;
  double joint_length = 0;
  std::size_t attempts = 0;
};

using StagePlanner = std::function<proto::MotionPlanResponse(
    const MotionPlanRequest&,
    const std::shared_ptr<scene::SimplePlanningScene>&)>;

/**
 * @brief Search complete plans in order of increasing stage index.
 * @param[in] stages Nonempty ordered stages with alternative requests.
 * @param[in] initial Frozen scene including the starting joint state.
 * @param[in] solve Planning pipeline invoked on isolated branch snapshots.
 * @param[in] timeout_seconds Shared wall clock budget across all candidates.
 * @param[in] interrupted Optional cancellation check between solver calls.
 * @return Shortest-duration complete plan, then least joint travel on ties.
 * Cancellation and failure never return an executable prefix.
 */
TaskPlan PlanStages(const std::vector<TaskStage>& stages,
                    const scene::SimplePlanningScene& initial,
                    const StagePlanner& solve, double timeout_seconds,
                    const std::function<bool()>& interrupted = {});

/** @brief Race independent pipelines on snapshots of the same initial scene.
 * The solver must support concurrent calls. Only the coordinating thread
 * invokes interrupted. By default rank by duration, travel and input order.
 */
TaskPlan PlanParallel(const MotionPlanRequest& request,
                      const std::vector<std::string>& planner_ids,
                      const scene::SimplePlanningScene& initial,
                      const StagePlanner& solve, double timeout_seconds,
                      const std::function<bool()>& interrupted = {},
                      bool first_success = false);

}  // namespace planner
}  // namespace automanip
