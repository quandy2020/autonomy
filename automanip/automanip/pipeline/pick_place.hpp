// Copyright 2026 The Openbot Authors
#pragma once

#include <optional>

#include "automanip/pipeline/task_planner.hpp"

namespace automanip {
namespace planner {

// Absolute joint positions in the configured gripper group.
struct GripperPostures {
  std::string group = "gripper";
  automsgs::msgs::sensor_msgs::JointState open;
  automsgs::msgs::sensor_msgs::JointState closed;
};

// Poses refer to the primary collision shape. The planning base must be the
// scene root. The grasp specifies the tip in object coordinates at yaw zero.
struct PickPlaceRequest {
  std::string object_id;
  automsgs::msgs::geometry_msgs::Pose object_to_tip;
  automsgs::msgs::geometry_msgs::Pose place_pose;
  std::vector<std::string> touch_links;
  std::size_t yaw_samples = 1;
  double approach_distance = 0.08;
  double lift_distance = 0.10;
  // Settings for free-space transfers. Local strokes use Pilz LIN.
  MotionPlanRequest motion;
  // Omit for arm-only planning. Supplying both targets adds open, close
  // and release motions and defers scene updates to their endpoints.
  std::optional<GripperPostures> gripper;
};

// Build six arm stages and optional gripper motions on the same snapshot
// subsequently used by PlanStages. No gripper actuation or changes to the live
// scene.
ErrorCode BuildPickPlaceStages(const PickPlaceRequest& request,
                               const scene::SimplePlanningScene& initial,
                               const std::string& tip,
                               std::vector<TaskStage>* stages);

}  // namespace planner
}  // namespace automanip
