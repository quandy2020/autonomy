/*
 * Copyright 2026 The Openbot Authors
 *
 * Motion plan request: protobuf wire payload + runtime shared_ptrs.
 */

#pragma once

#include <automsgs/msgs/geometry_msgs/inertia.pb.h>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>

#include "automanip/model/link_forward_kinematics.hpp"
#include "automanip/model/robot_model.hpp"
#include "automanip/proto/motion_plan.pb.h"

namespace automanip {

namespace collision {
class LinkCollisionModel;
}  // namespace collision
namespace common {
class CollisionInterface;
class KinematicsInterface;
}  // namespace common
namespace dynamics {
class DynamicsSolver;
}  // namespace dynamics
namespace scene {
class PlanningScene;
}  // namespace scene

namespace planner {
struct OmplPlannerConfig;

/**
 * @brief Planning request: @c pb holds serializable fields; pointers are runtime.
 */
class MotionPlanRequest {
 public:
  MotionPlanRequest();

  /** @brief Wire / serializable planning fields (automanip.proto). */
  ::automanip::proto::MotionPlanRequest pb;

  std::shared_ptr<const OmplPlannerConfig> ompl_config;

  // Cooperative stop for parallel pipelines. May be polled by planner threads.
  std::function<bool()> stop_requested;
  bool StopRequested() const { return stop_requested && stop_requested(); }

  // Opt-in check on the final timed samples, without changing commanded effort.
  bool check_effort_limits = false;
  // Also enables the check. Allow uniform time stretching of rest-to-rest
  // paths during planning only. Execution always checks the exact input.
  bool retime_for_effort_limits = false;
  // Opt in to acceleration-dependent RNEA commands at execution. Requires
  // timed derivatives and effort validation even without automatic retiming.
  bool inverse_dynamics_feedforward = false;
  bool RequiresEffortCheck() const {
    return check_effort_limits || retime_for_effort_limits ||
           inverse_dynamics_feedforward;
  }
  // By collision object ID. Mass in kg, COM in the primary shape frame (m),
  // tensor about the COM expressed in the same axes (kg m²).
  std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Inertia>
      payload_inertias;
  std::shared_ptr<const dynamics::DynamicsSolver> dynamics;
  std::shared_ptr<scene::PlanningScene> scene;
  std::shared_ptr<const collision::LinkCollisionModel> link_shapes;
  std::shared_ptr<common::CollisionInterface> collision;
  std::shared_ptr<common::KinematicsInterface> kinematics;
  std::shared_ptr<model::RobotModel> model;
  /** @brief Optional FK tree for full-chain CHOMP / collision. */
  std::shared_ptr<const model::LinkForwardKinematicsTree> link_tree;
};

}  // namespace planner
}  // namespace automanip
