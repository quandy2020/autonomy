/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/dispatch/move_group_interface.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>

#include "automanip/dispatch/capability/cartesian_capability.hpp"
#include "automanip/dispatch/capability/execute_capability.hpp"
#include "automanip/dispatch/capability/fk_ik_capability.hpp"
#include "automanip/dispatch/capability/plan_and_execute_capability.hpp"
#include "automanip/dispatch/capability/state_validation_capability.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"

namespace automanip {
namespace dispatch {
namespace {

::automanip::proto::MotionPlanResponse Fail(const char* error) {
  ::automanip::proto::MotionPlanResponse response;
  response.set_error(error);
  response.set_error_code(ErrorCode::FAILURE);
  return response;
}

double ClampScale(double scale) {
  if (!(scale > 0.0) || !std::isfinite(scale)) return 0.0;
  return std::min(scale, 1.0);
}

std::map<std::string, double> PositionsOf(
    const automsgs::msgs::sensor_msgs::JointState& state) {
  std::map<std::string, double> values;
  const int n = std::min(state.name_size(), state.position_size());
  for (int i = 0; i < n; ++i) values[state.name(i)] = state.position(i);
  return values;
}

}  // namespace

MoveGroupInterface::MoveGroupInterface(ManipulationServer* server)
    : server_(server) {
  if (server_) {
    const auto options = server_->options();
    if (group_.empty()) group_ = options.planning_group();
    if (planner_id_.empty()) planner_id_ = options.planner_id();
    pose_frame_ = options.base_frame();
    eef_link_ = options.tip_frame();
  }
}

void MoveGroupInterface::SetPlannerId(const std::string& planner_id) {
  planner_id_ = planner_id;
}

void MoveGroupInterface::SetGroup(const std::string& group) { group_ = group; }

void MoveGroupInterface::SetPlanningTime(double seconds) {
  pending_.pb.set_planning_time(seconds);
}

void MoveGroupInterface::SetNumPlanningAttempts(int attempts) {
  pending_.pb.set_max_attempts(attempts);
}

void MoveGroupInterface::SetMaxVelocityScalingFactor(double scale) {
  pending_.pb.set_velocity_scale(ClampScale(scale));
}

void MoveGroupInterface::SetMaxAccelerationScalingFactor(double scale) {
  pending_.pb.set_acceleration_scale(ClampScale(scale));
}

void MoveGroupInterface::SetGoalJointTolerance(double tolerance) {
  pending_.pb.set_goal_joint_tolerance(tolerance);
}

void MoveGroupInterface::SetGoalPositionTolerance(double tolerance) {
  pending_.pb.set_goal_position_tolerance(tolerance);
}

void MoveGroupInterface::SetGoalOrientationTolerance(double tolerance) {
  pending_.pb.set_goal_orientation_tolerance(tolerance);
}

void MoveGroupInterface::SetGoalTolerance(double tolerance) {
  SetGoalJointTolerance(tolerance);
  SetGoalPositionTolerance(tolerance);
  SetGoalOrientationTolerance(tolerance);
}

void MoveGroupInterface::SetWorkspace(double minx, double miny, double minz,
                                      double maxx, double maxy, double maxz) {
  auto* ws = pending_.pb.mutable_workspace_parameters();
  ws->mutable_min_corner()->set_x(minx);
  ws->mutable_min_corner()->set_y(miny);
  ws->mutable_min_corner()->set_z(minz);
  ws->mutable_max_corner()->set_x(maxx);
  ws->mutable_max_corner()->set_y(maxy);
  ws->mutable_max_corner()->set_z(maxz);
}

void MoveGroupInterface::SetStartState(
    const automsgs::msgs::sensor_msgs::JointState& start) {
  *pending_.pb.mutable_start_state() = start;
}

void MoveGroupInterface::SetStartStateToCurrentState() {
  SetStartState(GetCurrentState());
}

std::string MoveGroupInterface::PoseTargetLink(const std::string& link) const {
  if (!link.empty()) return link;
  if (!eef_link_.empty()) return eef_link_;
  return "ee";
}

void MoveGroupInterface::StorePoseTarget(
    const automsgs::msgs::geometry_msgs::Pose& pose, const std::string& link,
    bool replace) {
  const std::string tip = PoseTargetLink(link);
  auto& poses = pose_targets_[tip];
  if (replace || poses.empty()) {
    poses = {pose};
  } else {
    poses.back() = pose;
  }
  pending_.pb.clear_goal_state();
  pending_.pb.clear_cartesian_waypoints();
  if (tip == PoseTargetLink("")) {
    *pending_.pb.mutable_goal_pose() = poses.front();
  }
}

void MoveGroupInterface::SetPoseTarget(
    const automsgs::msgs::geometry_msgs::Pose& goal, const std::string& link) {
  StorePoseTarget(goal, link, true);
}

bool MoveGroupInterface::SetPositionTarget(double x, double y, double z,
                                           const std::string& link) {
  const auto stored = GetPoseTargets(link);
  auto pose = stored.empty() ? model::IdentityPose() : stored.front();
  pose.mutable_position()->set_x(x);
  pose.mutable_position()->set_y(y);
  pose.mutable_position()->set_z(z);
  StorePoseTarget(pose, link, true);
  return true;
}

bool MoveGroupInterface::SetRPYTarget(double roll, double pitch, double yaw,
                                      const std::string& link) {
  auto pose = model::PoseFromRollPitchYawXyz(roll, pitch, yaw, 0, 0, 0);
  const auto stored = GetPoseTargets(link);
  if (!stored.empty()) {
    pose.mutable_position()->CopyFrom(stored.front().position());
  }
  StorePoseTarget(pose, link, true);
  return true;
}

bool MoveGroupInterface::SetOrientationTarget(double x, double y, double z,
                                              double w,
                                              const std::string& link) {
  const auto stored = GetPoseTargets(link);
  auto pose = stored.empty() ? model::IdentityPose() : stored.front();
  pose.mutable_orientation()->set_x(x);
  pose.mutable_orientation()->set_y(y);
  pose.mutable_orientation()->set_z(z);
  pose.mutable_orientation()->set_w(w);
  StorePoseTarget(pose, link, true);
  return true;
}

bool MoveGroupInterface::SetPoseTargets(
    const std::vector<automsgs::msgs::geometry_msgs::Pose>& poses,
    const std::string& link) {
  if (poses.empty()) return false;
  const std::string tip = PoseTargetLink(link);
  pose_targets_[tip] = poses;
  pending_.pb.clear_goal_state();
  pending_.pb.clear_cartesian_waypoints();
  if (tip == PoseTargetLink("")) {
    *pending_.pb.mutable_goal_pose() = poses.front();
  }
  return true;
}

void MoveGroupInterface::ClearPoseTarget(const std::string& link) {
  pose_targets_.erase(PoseTargetLink(link));
  if (pose_targets_.empty()) {
    pending_.pb.clear_goal_pose();
    pending_.pb.clear_goal_constraints();
  }
}

void MoveGroupInterface::ClearPoseTargets() {
  pose_targets_.clear();
  pending_.pb.clear_goal_pose();
  pending_.pb.clear_goal_constraints();
}

automsgs::msgs::geometry_msgs::Pose MoveGroupInterface::GetPoseTarget(
    const std::string& link) const {
  const auto poses = GetPoseTargets(link);
  return poses.empty() ? pending_.pb.goal_pose() : poses.front();
}

std::vector<automsgs::msgs::geometry_msgs::Pose>
MoveGroupInterface::GetPoseTargets(const std::string& link) const {
  const auto it = pose_targets_.find(PoseTargetLink(link));
  if (it == pose_targets_.end()) return {};
  return it->second;
}

void MoveGroupInterface::SetPoseReferenceFrame(const std::string& frame) {
  pose_frame_ = frame;
  pending_.pb.set_planning_frame(frame);
}

bool MoveGroupInterface::SetEndEffectorLink(const std::string& link) {
  eef_link_ = link;
  pending_.pb.set_cartesian_speed_limited_link(link);
  return true;
}

std::string MoveGroupInterface::GetPlanningFrame() const {
  if (!pending_.pb.planning_frame().empty()) return pending_.pb.planning_frame();
  if (!pose_frame_.empty()) return pose_frame_;
  if (server_) return server_->options().base_frame();
  return {};
}

void MoveGroupInterface::SetJointValueTarget(
    const automsgs::msgs::sensor_msgs::JointState& goal) {
  pose_targets_.clear();
  pending_.pb.clear_goal_pose();
  pending_.pb.clear_cartesian_waypoints();
  pending_.pb.clear_goal_constraints();
  *pending_.pb.mutable_goal_state() = goal;
}

automsgs::msgs::sensor_msgs::JointState
MoveGroupInterface::MergeJointTarget(
    const std::map<std::string, double>& values) const {
  auto goal = pending_.pb.has_goal_state() ? pending_.pb.goal_state()
                                           : GetCurrentState();
  for (const auto& [name, q] : values) {
    bool found = false;
    for (int i = 0; i < goal.name_size(); ++i) {
      if (goal.name(i) != name) continue;
      if (i >= goal.position_size()) {
        while (goal.position_size() <= i) goal.add_position(0.0);
      }
      goal.set_position(i, q);
      found = true;
      break;
    }
    if (!found) {
      goal.add_name(name);
      goal.add_position(q);
    }
  }
  return goal;
}

bool MoveGroupInterface::SetJointValueTarget(
    const std::map<std::string, double>& values) {
  if (values.empty()) return false;
  SetJointValueTarget(MergeJointTarget(values));
  return true;
}

bool MoveGroupInterface::SetJointValueTarget(
    const std::vector<double>& values) {
  const auto names = GetJointNames();
  if (values.size() != names.size()) return false;
  automsgs::msgs::sensor_msgs::JointState goal;
  SetJointState(&goal, names, values);
  SetJointValueTarget(goal);
  return true;
}

bool MoveGroupInterface::SetJointValueTarget(const std::string& joint_name,
                                             double value) {
  return SetJointValueTarget({{joint_name, value}});
}

bool MoveGroupInterface::SetIkJointTarget(
    const automsgs::msgs::geometry_msgs::Pose& pose, bool approximate) {
  if (!server_) return false;
  auto* cap = dynamic_cast<FkIkCapability*>(server_->GetCapability("fk_ik"));
  if (!cap) return false;
  automsgs::msgs::sensor_msgs::JointState seed = GetCurrentState();
  if (pending_.pb.has_start_state()) seed = pending_.pb.start_state();
  automsgs::msgs::sensor_msgs::JointState solution = seed;
  const ErrorCode code = cap->ComputeIk(pose, seed, &solution, approximate);
  if (solution.position_size()) SetJointValueTarget(solution);
  return code == ErrorCode::SUCCESS ||
         (approximate && solution.position_size() > 0);
}

bool MoveGroupInterface::SetJointValueTarget(
    const automsgs::msgs::geometry_msgs::Pose& pose) {
  return SetIkJointTarget(pose, false);
}

bool MoveGroupInterface::SetApproximateJointValueTarget(
    const automsgs::msgs::geometry_msgs::Pose& pose) {
  return SetIkJointTarget(pose, true);
}

bool MoveGroupInterface::ApplyNamedState(const model::SrdfGroupState& state) {
  automsgs::msgs::sensor_msgs::JointState goal;
  for (std::size_t i = 0; i < state.joint_names.size(); ++i) {
    goal.add_name(state.joint_names[i]);
    goal.add_position(state.positions[i]);
  }
  SetJointValueTarget(goal);
  return true;
}

bool MoveGroupInterface::SetNamedTarget(const std::string& name) {
  const auto remembered = remembered_.find(name);
  if (remembered != remembered_.end()) {
    SetJointValueTarget(remembered->second);
    return true;
  }
  if (!server_ || !server_->model()) return false;
  const auto* state = server_->model()->GetGroupState(group_, name);
  if (!state) return false;
  return ApplyNamedState(*state);
}

void MoveGroupInterface::RememberJointValues(const std::string& name) {
  RememberJointValues(name, GetCurrentState());
}

void MoveGroupInterface::RememberJointValues(
    const std::string& name,
    const automsgs::msgs::sensor_msgs::JointState& state) {
  remembered_[name] = state;
}

void MoveGroupInterface::ForgetJointValues(const std::string& name) {
  remembered_.erase(name);
}

std::vector<std::string> MoveGroupInterface::GetNamedTargets() const {
  std::vector<std::string> names;
  for (const auto& [name, _] : remembered_) names.push_back(name);
  if (server_ && server_->model()) {
    for (const auto& state : server_->model()->GroupStates()) {
      if (state.group != group_) continue;
      if (std::find(names.begin(), names.end(), state.name) == names.end())
        names.push_back(state.name);
    }
  }
  return names;
}

std::map<std::string, double> MoveGroupInterface::GetNamedTargetValues(
    const std::string& name) const {
  const auto remembered = remembered_.find(name);
  if (remembered != remembered_.end()) return PositionsOf(remembered->second);
  if (!server_ || !server_->model()) return {};
  const auto* state = server_->model()->GetGroupState(group_, name);
  if (!state) return {};
  std::map<std::string, double> values;
  for (std::size_t i = 0; i < state->joint_names.size(); ++i) {
    values[state->joint_names[i]] = state->positions[i];
  }
  return values;
}

void MoveGroupInterface::SetRandomTarget() {
  automsgs::msgs::sensor_msgs::JointState goal;
  std::mt19937 rng{std::random_device{}()};
  const auto names =
      server_ && server_->model() ? server_->model()->GetJointNames(group_)
                                  : std::vector<std::string>{};
  for (const auto& name : names) {
    double lo = -1.0;
    double hi = 1.0;
    const auto* limits =
        server_->model() ? server_->model()->GetJointLimits(name) : nullptr;
    if (limits && limits->has_position_limits()) {
      lo = limits->min_position();
      hi = limits->max_position();
    }
    std::uniform_real_distribution<double> dist(lo, hi);
    goal.add_name(name);
    goal.add_position(dist(rng));
  }
  if (goal.position_size()) SetJointValueTarget(goal);
}

automsgs::msgs::sensor_msgs::JointState
MoveGroupInterface::GetJointValueTarget() const {
  return pending_.pb.goal_state();
}

void MoveGroupInterface::SetPathConstraints(
    const automsgs::msgs::moveit_msgs::Constraints& constraints) {
  pending_.pb.mutable_joint_constraints()->CopyFrom(
      constraints.joint_constraints());
  pending_.pb.mutable_position_constraints()->CopyFrom(
      constraints.position_constraints());
  pending_.pb.mutable_orientation_constraints()->CopyFrom(
      constraints.orientation_constraints());
}

bool MoveGroupInterface::SetPathConstraints(const std::string& name) {
  const auto it = named_constraints_.find(name);
  if (it == named_constraints_.end()) return false;
  SetPathConstraints(it->second);
  return true;
}

void MoveGroupInterface::RememberPathConstraints(const std::string& name) {
  RememberPathConstraints(name, GetPathConstraints());
}

void MoveGroupInterface::RememberPathConstraints(
    const std::string& name,
    const automsgs::msgs::moveit_msgs::Constraints& constraints) {
  if (!name.empty()) named_constraints_[name] = constraints;
}

void MoveGroupInterface::ForgetPathConstraints(const std::string& name) {
  named_constraints_.erase(name);
}

std::vector<std::string> MoveGroupInterface::GetKnownConstraints() const {
  std::vector<std::string> names;
  names.reserve(named_constraints_.size());
  for (const auto& [name, _] : named_constraints_) names.push_back(name);
  return names;
}

void MoveGroupInterface::SetPlanningPipelineId(const std::string& pipeline_id) {
  pending_.pb.set_pipeline_id(pipeline_id);
}

const std::string& MoveGroupInterface::GetPlanningPipelineId() const {
  return pending_.pb.pipeline_id();
}

automsgs::msgs::moveit_msgs::Constraints
MoveGroupInterface::GetPathConstraints() const {
  automsgs::msgs::moveit_msgs::Constraints constraints;
  constraints.mutable_joint_constraints()->CopyFrom(
      pending_.pb.joint_constraints());
  constraints.mutable_position_constraints()->CopyFrom(
      pending_.pb.position_constraints());
  constraints.mutable_orientation_constraints()->CopyFrom(
      pending_.pb.orientation_constraints());
  return constraints;
}

void MoveGroupInterface::ClearPathConstraints() {
  pending_.pb.clear_joint_constraints();
  pending_.pb.clear_position_constraints();
  pending_.pb.clear_orientation_constraints();
}

void MoveGroupInterface::SetTrajectoryConstraints(
    const automsgs::msgs::moveit_msgs::TrajectoryConstraints& constraints) {
  *pending_.pb.mutable_trajectory_constraints() = constraints;
}

automsgs::msgs::moveit_msgs::TrajectoryConstraints
MoveGroupInterface::GetTrajectoryConstraints() const {
  return pending_.pb.trajectory_constraints();
}

void MoveGroupInterface::ClearTrajectoryConstraints() {
  pending_.pb.clear_trajectory_constraints();
}

void MoveGroupInterface::AllowReplanning(bool flag) {
  pending_.replan_attempts = flag ? std::max(pending_.replan_attempts, 1u) : 0;
}

void MoveGroupInterface::SetReplanAttempts(std::uint32_t attempts) {
  pending_.replan_attempts = attempts;
}

void MoveGroupInterface::AllowLooking(bool flag) {
  pending_.look_around = flag;
  if (flag && pending_.look_around_attempts == 0) {
    pending_.look_around_attempts = 1;
  }
}

void MoveGroupInterface::SetLookAroundAttempts(std::uint32_t attempts) {
  pending_.look_around_attempts = attempts;
  pending_.look_around = attempts > 0;
}

void MoveGroupInterface::SetLookAroundSweep(std::function<bool()> sweep) {
  pending_.look_around_sweep = std::move(sweep);
  pending_.look_around = true;
  if (pending_.look_around_attempts == 0) pending_.look_around_attempts = 1;
}

void MoveGroupInterface::SetLookAroundPoses(
    const std::vector<automsgs::msgs::geometry_msgs::Pose>& poses) {
  pending_.pb.clear_look_poses();
  for (const auto& pose : poses) *pending_.pb.add_look_poses() = pose;
  if (!poses.empty()) {
    pending_.look_around = true;
    if (pending_.look_around_attempts == 0) {
      pending_.look_around_attempts = static_cast<std::uint32_t>(poses.size());
    }
  }
}

bool MoveGroupInterface::AttachObject(
    const automsgs::msgs::moveit_msgs::AttachedCollisionObject& object) {
  if (!server_ || !server_->scene()) return false;
  server_->scene()->AttachObject(object);
  return true;
}

bool MoveGroupInterface::AttachObject(
    const std::string& object_id, const std::string& link,
    const std::vector<std::string>& touch_links) {
  if (!server_ || !server_->scene()) return false;
  automsgs::msgs::moveit_msgs::AttachedCollisionObject attached;
  attached.set_link_name(link.empty() ? eef_link_ : link);
  for (const auto& touch : touch_links) attached.add_touch_links(touch);
  for (const auto& object : server_->scene()->GetCollisionObjects()) {
    if (object.id() != object_id) continue;
    *attached.mutable_object() = object;
    server_->scene()->AttachObject(attached);
    return true;
  }
  attached.mutable_object()->set_id(object_id);
  server_->scene()->AttachObject(attached);
  return true;
}

bool MoveGroupInterface::DetachObject(const std::string& object_id) {
  if (!server_ || !server_->scene()) return false;
  if (!object_id.empty()) {
    server_->scene()->DetachObject(object_id);
    return true;
  }
  const auto attached = server_->scene()->GetAttachedObjects();
  if (attached.size() != 1) return false;
  server_->scene()->DetachObject(attached.front().object().id());
  return true;
}

std::vector<std::string> MoveGroupInterface::GetJointNames() const {
  if (server_ && server_->model()) return server_->model()->GetJointNames(group_);
  return {};
}

std::vector<std::string> MoveGroupInterface::GetLinkNames() const {
  if (!server_ || !server_->model()) return {};
  const auto* group = server_->model()->GetJointModelGroup(group_);
  if (!group) return {};
  return {group->link_names().begin(), group->link_names().end()};
}

std::vector<double> MoveGroupInterface::GetCurrentJointValues() const {
  const auto state = GetCurrentState();
  const auto names = GetJointNames();
  std::vector<double> values(names.size(), 0.0);
  for (std::size_t i = 0; i < names.size(); ++i) {
    for (int j = 0; j < state.name_size() && j < state.position_size(); ++j) {
      if (state.name(j) == names[i]) {
        values[i] = state.position(j);
        break;
      }
    }
  }
  return values;
}

automsgs::msgs::geometry_msgs::Pose MoveGroupInterface::GetCurrentPose(
    const std::string& link) const {
  const auto state = GetCurrentState();
  const std::string tip = link.empty() ? eef_link_ : link;
  if (server_ && server_->model() && !tip.empty()) {
    automsgs::msgs::geometry_msgs::Pose pose;
    if (server_->model()->GetLinkForwardKinematicsTree().GetLinkPose(
            state, tip, &pose)) {
      return pose;
    }
  }
  if (server_) {
    auto* cap = dynamic_cast<FkIkCapability*>(server_->GetCapability("fk_ik"));
    automsgs::msgs::geometry_msgs::Pose pose;
    if (cap && cap->ComputeFk(state, &pose)) return pose;
  }
  return {};
}

std::vector<double> MoveGroupInterface::GetCurrentRPY(
    const std::string& link) const {
  double roll = 0.0;
  double pitch = 0.0;
  double yaw = 0.0;
  model::RollPitchYawFromPose(GetCurrentPose(link), &roll, &pitch, &yaw);
  return {roll, pitch, yaw};
}

bool MoveGroupInterface::CheckStateValidity(
    const automsgs::msgs::sensor_msgs::JointState& state) const {
  if (!server_) return false;
  auto* cap = dynamic_cast<StateValidationCapability*>(
      server_->GetCapability("state_validation"));
  if (cap) return cap->CheckState(state).valid();
  return server_->scene() && server_->scene()->IsStateValid(state);
}

planner::MotionPlanRequest MoveGroupInterface::MakeRequest() const {
  planner::MotionPlanRequest request = pending_;
  request.pb.set_planner_id(planner_id_);
  request.pb.set_group(group_);
  if (!pose_frame_.empty() && request.pb.planning_frame().empty())
    request.pb.set_planning_frame(pose_frame_);
  if (!pose_targets_.empty()) {
    request.pb.clear_goal_constraints();
    std::size_t count = 0;
    for (const auto& [_, poses] : pose_targets_) {
      count = std::max(count, poses.size());
    }
    for (std::size_t i = 0; i < count; ++i) {
      auto* goal = request.pb.add_goal_constraints();
      for (const auto& [link, poses] : pose_targets_) {
        if (i >= poses.size()) continue;
        auto* position = goal->add_position_constraints();
        position->set_link_name(link);
        *position->mutable_target()->mutable_pose() = poses[i];
        position->set_tolerance(request.pb.goal_position_tolerance());
        auto* orientation = goal->add_orientation_constraints();
        orientation->set_link_name(link);
        *orientation->mutable_orientation() = poses[i].orientation();
        *orientation->mutable_target()->mutable_pose() = poses[i];
        orientation->set_tolerance(request.pb.goal_orientation_tolerance());
      }
    }
    // Pose alternatives stay in goal_constraints so PlanCartesianGoals can
    // try each. Mixing a seed goal_pose with joint alternatives is rejected.
  }
  if (stop_.load()) request.stop_requested = [] { return true; };
  return request;
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::PlanToJointTarget(
    const automsgs::msgs::sensor_msgs::JointState& goal) {
  SetJointValueTarget(goal);
  return Plan();
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::PlanToPoseTarget(
    const automsgs::msgs::geometry_msgs::Pose& goal) {
  SetPoseTarget(goal);
  return Plan();
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::Plan() {
  if (!server_) return Fail("no server");
  return server_->Plan(MakeRequest());
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::Execute(
    const ::automanip::proto::MotionPlanResponse& plan) {
  if (!server_) return Fail("no server");
  auto* cap = dynamic_cast<ExecuteCapability*>(server_->GetCapability("execute"));
  if (!cap) return Fail("no execute capability");
  auto response = plan;
  const ErrorCode code = cap->Execute(plan.trajectory(), MakeRequest());
  if (code != ErrorCode::SUCCESS) {
    response.set_success(false);
    response.set_error_code(code);
    response.set_error(ErrorCodeName(code));
  }
  return response;
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::Move() {
  return PlanAndExecute(MakeRequest());
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::ComputeCartesianPath(
    const std::vector<automsgs::msgs::geometry_msgs::Pose>& waypoints) {
  return ComputeCartesianPath(waypoints, 0.0, 0.0, true);
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::ComputeCartesianPath(
    const std::vector<automsgs::msgs::geometry_msgs::Pose>& waypoints,
    double eef_step, double jump_threshold, bool avoid_collisions) {
  if (!server_) return Fail("no server");
  auto* cap =
      dynamic_cast<CartesianCapability*>(server_->GetCapability("cartesian"));
  if (!cap) return Fail("no cartesian capability");
  auto request = MakeRequest();
  request.pb.clear_cartesian_waypoints();
  for (const auto& pose : waypoints)
    *request.pb.add_cartesian_waypoints() = pose;
  request.pb.set_planner_id("cartesian");
  if (eef_step > 0.0) request.pb.mutable_cartesian_options()->set_max_step(eef_step);
  if (jump_threshold > 0.0) {
    request.pb.mutable_cartesian_options()->set_jump_threshold(jump_threshold);
  }
  request.check_collisions = avoid_collisions;
  return cap->Plan(request);
}

::automanip::proto::MotionPlanResponse MoveGroupInterface::PlanAndExecute(
    const planner::MotionPlanRequest& request) {
  if (!server_) return Fail("no server");
  auto* cap = dynamic_cast<dispatch::PlanAndExecuteCapability*>(
      server_->GetCapability("plan_and_execute"));
  if (!cap) return Fail("no plan_and_execute capability");
  return cap->Run(request);
}

planner::TaskPlan MoveGroupInterface::PlanPickPlace(
    const planner::PickPlaceRequest& request, double timeout_seconds) {
  planner::TaskPlan failure;
  failure.code = ErrorCode::FAILURE;
  failure.error = "no server";
  if (!server_) return failure;
  return server_->PlanPickPlace(request, timeout_seconds);
}

ErrorCode MoveGroupInterface::Pick(const planner::PickPlaceRequest& request,
                                   double timeout_seconds,
                                   const ManipulationServer::ConfirmGrasp& confirm) {
  if (!server_) return ErrorCode::FAILURE;
  if (confirm) {
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::duration<double>(std::max(0.0, timeout_seconds));
    auto bounded = [confirm, deadline](
                       bool holding,
                       const automsgs::msgs::sensor_msgs::JointState& state) {
      if (std::chrono::steady_clock::now() > deadline) return false;
      return confirm(holding, state);
    };
    return server_->PlanAndExecutePickPlace(request, timeout_seconds, bounded);
  }
  return PlanPickPlace(request, timeout_seconds).code;
}

ErrorCode MoveGroupInterface::Place(const planner::PickPlaceRequest& request,
                                    double timeout_seconds,
                                    const ManipulationServer::ConfirmGrasp& confirm) {
  return Pick(request, timeout_seconds, confirm);
}

void MoveGroupInterface::Stop() {
  stop_.store(true);
  if (server_) server_->CancelExecution();
}

automsgs::msgs::sensor_msgs::JointState MoveGroupInterface::GetCurrentState()
    const {
  if (server_ && server_->scene()) return server_->scene()->GetCurrentState();
  return {};
}

}  // namespace dispatch
}  // namespace automanip
