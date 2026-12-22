/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/plan_conversion.hpp"

#include <cmath>
#include <vector>

#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"

namespace automanip {
namespace planner {
namespace {

automsgs::msgs::moveit_msgs::MoveItErrorCodes::Code ToProtoCode(ErrorCode code) {
  using C = automsgs::msgs::moveit_msgs::MoveItErrorCodes;
  // The internal codes are a numeric subset of MoveItErrorCodes, including
  // the legacy spellings for sensor acquisition and IK failure.
  const int value = static_cast<int>(code);
  return value && proto::ErrorCode_IsValid(value) && C::Code_IsValid(value)
             ? static_cast<C::Code>(value)
             : C::FAILURE;
}

ErrorCode FromProtoCode(
    automsgs::msgs::moveit_msgs::MoveItErrorCodes::Code code) {
  const int value = static_cast<int>(code);
  return value && proto::ErrorCode_IsValid(value)
             ? static_cast<ErrorCode>(value)
             : ErrorCode::FAILURE;
}

void PoseToMessage(const automsgs::msgs::geometry_msgs::Pose& pose,
               automsgs::msgs::geometry_msgs::Pose* out) {
  if (!out) {
    return;
  }
  *out = pose;
}

void PoseFromMessage(const automsgs::msgs::geometry_msgs::Pose& msg,
                 automsgs::msgs::geometry_msgs::Pose* out) {
  if (!out) {
    return;
  }
  *out = msg;
}

// Keep an explicitly empty seed on malformed input. The optimizer rejects
// it instead of silently replacing a requested path with interpolation.
automsgs::msgs::trajectory_msgs::JointTrajectory ReadSeed(
    const automsgs::msgs::moveit_msgs::MotionPlanRequest& msg) {
  const auto& knots = msg.trajectory_constraints().constraints();
  if (msg.reference_trajectories_size()) {
    if (msg.reference_trajectories_size() != 1 || !knots.empty()) return {};
    const auto& reference = msg.reference_trajectories(0);
    if (reference.joint_trajectory_size() != 1 ||
        reference.cartesian_trajectory_size())
      return {};
    return reference.joint_trajectory(0);
  }

  // STOMP also accepts a sequence of named joint constraints, one set per knot.
  automsgs::msgs::trajectory_msgs::JointTrajectory seed;
  std::vector<std::string> order;
  for (const auto& knot : knots) {
    if (!knot.joint_constraints_size() || knot.position_constraints_size() ||
        knot.orientation_constraints_size() ||
        knot.visibility_constraints_size())
      return {};
    automsgs::msgs::sensor_msgs::JointState state;
    for (const auto& joint : knot.joint_constraints()) {
      if (joint.joint_name().empty() || !std::isfinite(joint.position()))
        return {};
      state.add_name(joint.joint_name());
      state.add_position(joint.position());
    }
    if (order.empty()) order.assign(state.name().begin(), state.name().end());
    if (state.name_size() != static_cast<int>(order.size())) return {};
    const auto aligned = GroupPositions(state, order);
    if (!aligned.position_size()) return {};
    AddTrajectoryPoint(&seed, aligned, seed.points_size());
  }
  return seed;
}

}  // namespace

automsgs::msgs::moveit_msgs::MotionPlanRequest ToMessage(
    const MotionPlanRequest& request) {
  automsgs::msgs::moveit_msgs::MotionPlanRequest msg;
  msg.set_group_name(request.pb.group());
  if (request.pb.has_cartesian_options()) {
    *msg.mutable_cartesian_options() = request.pb.cartesian_options();
  }
  msg.set_planner_id(request.pb.planner_id());
  msg.set_pipeline_id(request.pb.pipeline_id());
  *msg.mutable_goal_constraints() = request.pb.goal_constraints();
  if (request.pb.has_trajectory_constraints()) {
    *msg.mutable_trajectory_constraints() = request.pb.trajectory_constraints();
  }
  *msg.mutable_trajectory_optimizers() = request.pb.trajectory_optimizers();
  if (request.pb.has_reference_trajectory())
    *msg.add_reference_trajectories()->add_joint_trajectory() =
        request.pb.reference_trajectory();
  *msg.mutable_start_state() = scene::ToMessage(request.pb.start_state());
  *msg.mutable_goal_state() = scene::ToMessage(request.pb.goal_state());
  if (request.pb.has_goal_pose()) {
    PoseToMessage(request.pb.goal_pose(), msg.mutable_goal_pose()->mutable_pose());
  }
  for (const auto& wp : request.pb.cartesian_waypoints()) {
    PoseToMessage(wp, msg.add_cartesian_waypoints()->mutable_pose());
  }
  msg.set_allowed_planning_time(request.pb.planning_time());
  msg.set_num_planning_attempts(request.pb.max_attempts());
  msg.set_max_velocity_scaling_factor(request.pb.velocity_scale());
  msg.set_max_acceleration_scaling_factor(request.pb.acceleration_scale());
  for (const auto& jc : request.pb.joint_constraints()) {
    *msg.mutable_path_constraints()->add_joint_constraints() = jc;
  }
  for (const auto& pc : request.pb.position_constraints()) {
    *msg.mutable_path_constraints()->add_position_constraints() = pc;
  }
  for (const auto& oc : request.pb.orientation_constraints()) {
    *msg.mutable_path_constraints()->add_orientation_constraints() = oc;
  }
  if (request.pb.has_workspace_parameters()) {
    *msg.mutable_workspace_parameters() = request.pb.workspace_parameters();
  }
  msg.set_max_cartesian_speed(request.pb.max_cartesian_speed());
  msg.set_cartesian_speed_limited_link(
      request.pb.cartesian_speed_limited_link());
  return msg;
}

MotionPlanRequest FromMessage(
    const automsgs::msgs::moveit_msgs::MotionPlanRequest& msg) {
  MotionPlanRequest request;
  request.pb.set_group(msg.group_name());
  if (msg.has_cartesian_options()) {
    *request.pb.mutable_cartesian_options() = msg.cartesian_options();
  }
  request.pb.set_planner_id(msg.planner_id());
  request.pb.set_pipeline_id(msg.pipeline_id());
  *request.pb.mutable_goal_constraints() = msg.goal_constraints();
  if (msg.has_trajectory_constraints()) {
    *request.pb.mutable_trajectory_constraints() = msg.trajectory_constraints();
  }
  *request.pb.mutable_trajectory_optimizers() = msg.trajectory_optimizers();
  if (msg.reference_trajectories_size() ||
      msg.trajectory_constraints().constraints_size())
    *request.pb.mutable_reference_trajectory() = ReadSeed(msg);
  *request.pb.mutable_start_state() = scene::FromMessage(msg.start_state());
  *request.pb.mutable_goal_state() = scene::FromMessage(msg.goal_state());
  if (msg.has_goal_pose()) {
    PoseFromMessage(msg.goal_pose().pose(), request.pb.mutable_goal_pose());
  } else {
    request.pb.clear_goal_pose();
  }
  for (const auto& wp : msg.cartesian_waypoints()) {
    automsgs::msgs::geometry_msgs::Pose pose;
    PoseFromMessage(wp.pose(), &pose);
    *request.pb.add_cartesian_waypoints() = pose;
  }
  if (msg.allowed_planning_time() != 0) {
    request.pb.set_planning_time(msg.allowed_planning_time());
  }
  if (msg.num_planning_attempts() != 0) {
    request.pb.set_max_attempts(msg.num_planning_attempts());
  }
  if (msg.max_velocity_scaling_factor() != 0) {
    request.pb.set_velocity_scale(msg.max_velocity_scaling_factor());
  }
  if (msg.max_acceleration_scaling_factor() != 0) {
    request.pb.set_acceleration_scale(msg.max_acceleration_scaling_factor());
  }
  for (const auto& jc : msg.path_constraints().joint_constraints()) {
    *request.pb.add_joint_constraints() = jc;
  }
  for (const auto& pc : msg.path_constraints().position_constraints()) {
    *request.pb.add_position_constraints() = pc;
  }
  for (const auto& oc : msg.path_constraints().orientation_constraints()) {
    *request.pb.add_orientation_constraints() = oc;
  }
  if (msg.has_workspace_parameters()) {
    *request.pb.mutable_workspace_parameters() = msg.workspace_parameters();
  }
  request.pb.set_max_cartesian_speed(msg.max_cartesian_speed());
  request.pb.set_cartesian_speed_limited_link(
      msg.cartesian_speed_limited_link());
  return request;
}

automsgs::msgs::moveit_msgs::MotionPlanResponse ToMessage(
    const ::automanip::proto::MotionPlanResponse& response) {
  automsgs::msgs::moveit_msgs::MotionPlanResponse msg;
  msg.set_success(response.success());
  msg.set_cartesian_fraction(response.cartesian_fraction());
  msg.mutable_error_code()->set_val(ToProtoCode(response.error_code()));
  msg.set_error(response.error());
  *msg.mutable_trajectory() = scene::ToMessage(response.trajectory());
  return msg;
}

::automanip::proto::MotionPlanResponse FromMessage(
    const automsgs::msgs::moveit_msgs::MotionPlanResponse& msg) {
  ::automanip::proto::MotionPlanResponse response;
  response.set_success(msg.success());
  response.set_cartesian_fraction(msg.cartesian_fraction());
  response.set_error_code(FromProtoCode(
      static_cast<automsgs::msgs::moveit_msgs::MoveItErrorCodes::Code>(
          msg.error_code().val())));
  response.set_error(msg.error());
  *response.mutable_trajectory() = scene::FromMessage(msg.trajectory());
  return response;
}

}  // namespace planner
}  // namespace automanip
