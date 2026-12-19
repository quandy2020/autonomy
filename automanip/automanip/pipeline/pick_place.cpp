// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/pick_place.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"

namespace automanip {
namespace planner {
namespace {
using Pose = automsgs::msgs::geometry_msgs::Pose;

bool RigidPose(const Pose& pose) {
  const auto& p = pose.position();
  const auto& q = pose.orientation();
  return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z()) &&
         std::abs(q.w() * q.w() + q.x() * q.x() + q.y() * q.y() +
                  q.z() * q.z() - 1) < 1e-6;
}

Pose Raised(Pose pose, double distance) {
  pose.mutable_position()->set_z(pose.position().z() + distance);
  return pose;
}
}  // namespace

ErrorCode BuildPickPlaceStages(const PickPlaceRequest& request,
                               const scene::SimplePlanningScene& initial,
                               const std::string& tip,
                               std::vector<TaskStage>* stages) {
  if (!stages) return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  stages->clear();
  const auto& pb = request.motion.pb;
  if (!request.yaw_samples || request.yaw_samples > 128 ||
      !std::isfinite(request.approach_distance) ||
      request.approach_distance <= 0 || !std::isfinite(request.lift_distance) ||
      request.lift_distance <= 0 || !RigidPose(request.object_to_tip) ||
      !RigidPose(request.place_pose) || pb.has_goal_pose() ||
      pb.has_goal_state() || pb.sequence_size() ||
      pb.cartesian_waypoints_size())
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  if (request.gripper) {
    const auto& grip = *request.gripper;
    auto closed = grip.closed;
    if (grip.group.empty() || grip.group == pb.group())
      return ErrorCode::INVALID_GROUP_NAME;
    if (!grip.open.name_size() || !closed.name_size() ||
        !AlignGoalPositions(grip.open, &closed) ||
        std::equal(grip.open.position().begin(), grip.open.position().end(),
                   closed.position().begin()))
      return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  }
  const auto tree = initial.GetLinkTree();
  if (!tree) return ErrorCode::INVALID_PLANNING_SCENE;
  const auto& links = tree->LinkNames();
  const auto unknown = [&](const std::string& link) {
    return link.empty() ||
           std::find(links.begin(), links.end(), link) == links.end();
  };
  if (unknown(tip) || std::any_of(request.touch_links.begin(),
                                  request.touch_links.end(), unknown))
    return ErrorCode::INVALID_LINK_NAME;
  const auto world = initial.GetCollisionObjects();
  const auto item = std::find_if(
      world.begin(), world.end(),
      [&](const auto& object) { return object.id() == request.object_id; });
  if (request.object_id.empty() || item == world.end())
    return ErrorCode::INVALID_OBJECT_NAME;
  const auto source = scene::GetObjectPose(*item);
  if ((!scene::HasPrimitive(*item) && !scene::HasMesh(*item)) ||
      !RigidPose(source))
    return ErrorCode::INVALID_PLANNING_SCENE;

  enum Stage : std::size_t {
    Approach,
    Grasp,
    Lift,
    Transfer,
    Lower,
    Retreat,
    Count
  };
  stages->resize(Count);
  auto& plan = *stages;
  for (auto& stage : plan) stage.goal_link = tip;
  for (std::size_t i = 1; i < Count; ++i) plan[i].match_stage = Approach;
  auto& payload = plan[Grasp].attach.emplace_back();
  payload.mutable_object()->set_id(request.object_id);
  payload.set_link_name(tip);
  for (const auto& link : request.touch_links) payload.add_touch_links(link);
  plan[Lower].detach.push_back(request.object_id);
  plan[Lower].release_pose = request.place_pose;
  for (auto i : {Grasp, Lower, Retreat}) {
    plan[i].temporary_contacts.emplace_back(tip, request.object_id);
    for (const auto& link : request.touch_links)
      plan[i].temporary_contacts.emplace_back(link, request.object_id);
  }
  const auto add = [&](Stage stage, const Pose& goal) {
    auto& motion = plan[stage].alternatives.emplace_back(request.motion);
    if (stage != Approach) motion.pb.clear_start_state();
    if (stage != Approach && stage != Transfer)
      motion.pb.set_planner_id("pilz_lin");
    *motion.pb.mutable_goal_pose() = goal;
  };
  const auto back =
      model::PoseFromRollPitchYawXyz(0, 0, 0, 0, 0, -request.approach_distance);
  for (std::size_t i = 0; i < request.yaw_samples; ++i) {
    const auto yaw = model::PoseFromAxisAngle(
        0, 0, 1, 2 * std::acos(-1.0) * i / request.yaw_samples);
    const auto offset = model::ComposePoses(yaw, request.object_to_tip);
    const auto grasp = model::ComposePoses(source, offset);
    const auto place = model::ComposePoses(request.place_pose, offset);
    add(Approach, model::ComposePoses(grasp, back));
    add(Grasp, grasp);
    add(Lift, Raised(grasp, request.lift_distance));
    add(Transfer, Raised(place, request.lift_distance));
    add(Lower, place);
    add(Retreat, model::ComposePoses(place, back));
  }
  if (request.gripper) {
    const auto& grip = *request.gripper;
    const auto stroke = [&](const auto& target) {
      TaskStage stage;
      auto& move = stage.alternatives.emplace_back();
      move.pb.set_group(grip.group);
      move.pb.set_planner_id("pilz_ptp");
      move.pb.set_planning_time(pb.planning_time());
      move.pb.set_velocity_scale(pb.velocity_scale());
      move.pb.set_acceleration_scale(pb.acceleration_scale());
      move.pb.set_max_velocity(pb.max_velocity());
      move.pb.set_max_acceleration(pb.max_acceleration());
      move.pb.set_goal_joint_tolerance(pb.goal_joint_tolerance());
      move.pb.set_goal_position_tolerance(pb.goal_position_tolerance());
      move.pb.set_goal_orientation_tolerance(pb.goal_orientation_tolerance());
      // The gripper has its own controller. Do not copy arm feedforward.
      move.check_effort_limits = request.motion.check_effort_limits;
      move.retime_for_effort_limits = request.motion.retime_for_effort_limits;
      move.payload_inertias = request.motion.payload_inertias;
      *move.pb.mutable_goal_state() = target;
      return stage;
    };
    auto open = stroke(grip.open);
    auto close = stroke(grip.closed);
    auto release = stroke(grip.open);
    if (pb.has_start_state())
      *open.alternatives.front().pb.mutable_start_state() = pb.start_state();
    for (auto& motion : plan[Approach].alternatives)
      motion.pb.clear_start_state();
    close.temporary_contacts = plan[Grasp].temporary_contacts;
    close.attach.swap(plan[Grasp].attach);
    release.temporary_contacts = plan[Lower].temporary_contacts;
    release.detach.swap(plan[Lower].detach);
    release.release_pose.swap(plan[Lower].release_pose);
    // Pre-opening is independent of yaw. All arm strokes bind to approach.
    for (std::size_t i = 1; i < Count; ++i) plan[i].match_stage = 1;
    plan.insert(plan.begin() + Retreat, std::move(release));
    plan.insert(plan.begin() + Lift, std::move(close));
    plan.insert(plan.begin(), std::move(open));
  }
  return ErrorCode::SUCCESS;
}

}  // namespace planner
}  // namespace automanip
