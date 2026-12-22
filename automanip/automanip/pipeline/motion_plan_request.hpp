/*
 * Copyright 2026 The Openbot Authors
 *
 * Motion plan request: protobuf wire payload + runtime shared_ptrs.
 */

#pragma once

#include <automsgs/msgs/geometry_msgs/inertia.pb.h>
#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/sensor_msgs/joint_state.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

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

  // MoveIt FixStartStateBounds / FixStartStateCollision state. Pre-plan
  // adapters record the start states they replaced here, earliest first: the
  // measured state precedes any intermediate repaired state. The pipeline
  // prepends them as leading waypoints so execution starts at the measured
  // configuration and moves smoothly into the planned trajectory.
  std::vector<automsgs::msgs::sensor_msgs::JointState> start_state_prefixes;
  // Maximum time offset (s) between a prefix waypoint and the next waypoint
  // (MoveIt start_state_max_dt).
  double start_state_max_dt = 0.5;
  // Maximum distance outside joint limits that FixStartStateBounds tolerates
  // before clamping (MoveIt start_state_max_bounds_error).
  double start_state_max_bounds_error = 0.05;
  // Jiggle radius as a fraction of the joint's maximum extent (MoveIt
  // jiggle_fraction).
  double jiggle_fraction = 0.02;
  // Number of random sampling attempts to find a collision-free start state
  // (MoveIt max_sampling_attempts).
  int max_sampling_attempts = 100;
  // Default half-extent (m) written by FixWorkspaceBounds (MoveIt
  // default_workspace_bounds).
  double default_workspace_bound = 10.0;
  // Pose of a named frame in the planning frame. Autolink stand-in for ROS TF
  // lookups used by ResolveConstraintFrames.
  std::unordered_map<std::string, automsgs::msgs::geometry_msgs::Pose>
      frame_poses;
  // Optional Autolink / test sink for DisplayMotionPath (no ROS RViz).
  std::function<void(const automsgs::msgs::trajectory_msgs::JointTrajectory&)>
      display_planned_path;
  // MoveIt computeCartesianPath(avoid_collisions). CheckIKState / Cartesian
  // interpolation skip the scene when false.
  bool check_collisions = true;
  // MoveIt allowReplanning / setReplanAttempts. Execution retries a Plan()
  // from the stopped state when the scene invalidates the path.
  std::uint32_t replan_attempts = 0;
  // MoveIt allowLooking: refresh the scene and replan after a failed plan.
  bool look_around = false;
  std::uint32_t look_around_attempts = 0;
  // Optional camera / occupancy sweep. Return true if the scene changed.
  std::function<bool()> look_around_sweep;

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
