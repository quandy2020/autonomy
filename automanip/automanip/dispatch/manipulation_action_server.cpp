/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/dispatch/manipulation_action_server.hpp"

#include "automanip/plugin_ids.hpp"

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "autonomy/common/logging.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/constants.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/pipeline/plan_conversion.hpp"
#include "automanip/dispatch/capability/apply_planning_scene_capability.hpp"
#include "automanip/motion/scene/scene_message_conversion.hpp"
#include "automanip/motion/scene/scene_monitor.hpp"

namespace automanip {
namespace dispatch {
namespace {

planner::MotionPlanRequest ToRequest(
    const ManipulationActionServer::ActionT::Goal& goal) {
  if (goal.has_motion_plan()) {
    auto request = planner::FromMessage(goal.motion_plan());
    if (request.pb.group().empty() && !goal.group().empty()) {
      request.pb.set_group(goal.group());
    }
    if (request.pb.planner_id().empty() && !goal.planner().empty()) {
      request.pb.set_planner_id(goal.planner());
    }
    return request;
  }

  planner::MotionPlanRequest request;
  request.pb.set_group(goal.group());
  request.pb.set_planner_id(goal.planner());
  SetJointState(
      request.pb.mutable_goal_state(),
      std::vector<std::string>(goal.joint_names().begin(),
                               goal.joint_names().end()),
      std::vector<double>(goal.joint_positions().begin(),
                          goal.joint_positions().end()));
  if (goal.has_pose()) {
    const auto& p = goal.pose().pose().position();
    const auto& q = goal.pose().pose().orientation();
    SetPose(request.pb.mutable_goal_pose(), p.x(), p.y(), p.z(), q.x(), q.y(), q.z(),
            q.w());
  }
  return request;
}

void FillTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& traj,
    ManipulationActionServer::ActionT::Result* result) {
  if (!result || traj.points_size() == 0) {
    return;
  }
  *result->mutable_trajectory() = scene::ToMessage(traj);
}

void FillStatus(ManipulationServer* server,
                ManipulationActionServer::ActionT::Result* result) {
  if (!server || !result) return;
  const auto snap = server->GetOperatorStatus();
  result->set_ready(snap.ready);
  result->set_executing(snap.executing);
  result->set_loopback(snap.loopback);
  result->set_motion_stopped(snap.motion_stopped);
  result->set_group(snap.group);
  result->set_planner_id(snap.planner_id);
  result->set_last_plan_duration_seconds(snap.last_plan_duration_seconds);
  *result->mutable_joints() = snap.joints;
  result->clear_named_states();
  for (const auto& name : snap.named_states) result->add_named_states(name);
  result->clear_object_ids();
  for (const auto& id : snap.object_ids) result->add_object_ids(id);
  result->clear_pipelines();
  for (const auto& id : snap.pipelines) result->add_pipelines(id);
  if (result->detail().empty() && !snap.detail.empty()) {
    result->set_detail(snap.detail);
  }
}

}  // namespace

ManipulationActionServer::ManipulationActionServer(ManipulationServer* server)
    : server_(server) {}

bool ManipulationActionServer::Init(
    const std::shared_ptr<autolink::Node>& node,
    const std::string& action_name) {
  if (!server_ || !node) {
    return false;
  }
  const std::string name =
      action_name.empty() ? kManipulationAction : action_name;

  std::lock_guard<std::mutex> lock(mutex_);
  stopping_ = false;
  action_server_ = std::make_shared<ServerT>(
      node, name, [this]() { ExecuteCallback(); });
  AINFO << "ManipulationActionServer listening on " << name;
  return true;
}

void ManipulationActionServer::Shutdown() {
  stopping_ = true;
  std::shared_ptr<ServerT> previous;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    previous.swap(action_server_);
  }
  // Deactivation may wait for callbacks that also acquire mutex_.
  previous.reset();
}

void ManipulationActionServer::ExecuteCallback() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_ || !action_server_ || !server_) {
    return;
  }

  const auto goal = action_server_->GetCurrentGoal();
  if (!goal) {
    return;
  }

  auto feedback = std::make_shared<ActionT::Feedback>();
  feedback->set_status(::autonomy::task::proto::RUNNING);
  feedback->set_progress(0.0f);
  action_server_->PublishFeedback(feedback);

  if (goal->cmd() == ::autonomy::task::proto::CANCEL) {
    server_->CancelExecution();
    const bool stopped =
        server_->WaitUntilMotionStopped(std::chrono::milliseconds(1000));
    auto result = std::make_shared<ActionT::Result>();
    result->set_protocol_version(kProtocolVersion);
    FillStatus(server_, result.get());
    result->set_motion_stopped(stopped);
    result->set_status(::autonomy::task::proto::CANCELED);
    result->set_error_code(static_cast<int32_t>(ErrorCode::PREEMPTED));
    result->set_detail(stopped ? "commands_stopped (not e-stop)"
                               : "cancel sent, still executing");
    action_server_->SucceededCurrent(result);
    return;
  }

  auto interrupted = [this]() {
    if (stopping_ || action_server_->IsCancelRequested()) return true;
    if (!action_server_->IsPreemptRequested()) return false;
    const auto pending = action_server_->GetPendingGoal();
    return pending && (pending->cmd() == ::autonomy::task::proto::CANCEL ||
                       pending->replace_execution());
  };
  const auto options = server_->options();
  auto result = std::make_shared<ActionT::Result>();
  result->set_protocol_version(kProtocolVersion);
  FillStatus(server_, result.get());
  if (goal->capability() == "query_ready" || goal->capability() == "ready" ||
      goal->capability() == "query_status" || goal->capability() == "status") {
    result->set_status(::autonomy::task::proto::SUCCEEDED);
    result->set_error_code(static_cast<int32_t>(ErrorCode::SUCCESS));
    action_server_->SucceededCurrent(result);
    return;
  }
  if (goal->has_collision_object()) {
    scene::SceneDiff diff;
    const auto& object = goal->collision_object();
    if (object.operation() ==
        automsgs::msgs::moveit_msgs::CollisionObject::REMOVE) {
      diff.remove.push_back(object.id());
    } else {
      diff.add.push_back(object);
    }
    auto* cap = dynamic_cast<ApplyPlanningSceneCapability*>(
        server_->GetCapability("apply_planning_scene"));
    if (!cap || !cap->Apply(diff)) {
      result->set_status(::autonomy::task::proto::FAILED);
      result->set_error("apply_planning_scene failed");
      result->set_error_code(static_cast<int32_t>(ErrorCode::INVALID_PLANNING_SCENE));
      action_server_->TerminateCurrent(result);
      return;
    }
    result->set_status(::autonomy::task::proto::SUCCEEDED);
    result->set_error_code(static_cast<int32_t>(ErrorCode::SUCCESS));
    action_server_->SucceededCurrent(result);
    return;
  }

  auto request = ToRequest(*goal);
  if (!goal->named_state().empty() && request.pb.goal_state().name_size() == 0) {
    const std::string group = request.pb.group().empty()
                                  ? options.planning_group()
                                  : request.pb.group();
    const auto* named =
        server_->model() ? server_->model()->GetGroupState(group, goal->named_state())
                         : nullptr;
    if (!named) {
      result->set_status(::autonomy::task::proto::FAILED);
      result->set_error("unknown named_state");
      result->set_detail(goal->named_state());
      result->set_error_code(static_cast<int32_t>(ErrorCode::INVALID_GOAL_CONSTRAINTS));
      action_server_->TerminateCurrent(result);
      return;
    }
    SetJointState(request.pb.mutable_goal_state(), named->joint_names,
                  named->positions);
  }
  if (goal->capability() == "cartesian_path" || goal->capability() == "cartesian") {
    request.pb.set_planner_id("cartesian");
  }
  const auto& id = request.pb.planner_id().empty() ? options.planner_id()
                                                   : request.pb.planner_id();
  if (ResolvePluginAlias(id) == "CartesianPlanner") {
    auto frame_ok = [&](const auto& pose) {
      const auto& frame = pose.header().frame_id();
      return frame.empty() || frame == options.base_frame();
    };
    const auto& motion = goal->motion_plan();
    bool valid = goal->has_motion_plan() ? frame_ok(motion.goal_pose())
                                         : frame_ok(goal->pose());
    for (const auto& waypoint : motion.cartesian_waypoints()) {
      valid = valid && frame_ok(waypoint);
    }
    if (!valid) {
      result->set_status(::autonomy::task::proto::FAILED);
      result->set_error("Cartesian poses must use the group base frame");
      result->set_error_code(static_cast<int32_t>(ErrorCode::FRAME_TRANSFORM_FAILURE));
      action_server_->TerminateCurrent(result);
      return;
    }
  }
  if (goal->execute() && goal->replan_attempts() &&
      (!options.use_joint_trajectory_controller() ||
       request.pb.cartesian_waypoints_size() || request.pb.sequence_size())) {
    result->set_status(::autonomy::task::proto::FAILED);
    result->set_error(
        "Replanning requires hardware feedback and a single goal");
    result->set_error_code(
        static_cast<int32_t>(ErrorCode::INVALID_GOAL_CONSTRAINTS));
    action_server_->TerminateCurrent(result);
    return;
  }
  auto plan = server_->Plan(request);
  result->set_cartesian_fraction(plan.cartesian_fraction());
  result->set_protocol_version(plan.protocol_version()
                                   ? plan.protocol_version()
                                   : kProtocolVersion);
  if (!plan.detail().empty()) result->set_detail(plan.detail());
  if (interrupted()) {
    result->set_status(::autonomy::task::proto::CANCELED);
    result->set_error_code(static_cast<int32_t>(ErrorCode::PREEMPTED));
    action_server_->TerminateCurrent(result);
    return;
  }
  if (!plan.success()) {
    result->set_status(::autonomy::task::proto::FAILED);
    result->set_error(plan.error());
    if (result->detail().empty() && !plan.detail().empty()) {
      result->set_detail(plan.detail());
    }
    result->set_error_code(static_cast<int32_t>(plan.error_code()));
    action_server_->TerminateCurrent(result);
    return;
  }

  feedback->set_progress(0.5f);
  feedback->set_executing(goal->execute());
  feedback->set_phase(goal->execute() ? "execute" : "plan");
  action_server_->PublishFeedback(feedback);

  if (goal->execute()) {
    const ErrorCode code = server_->ExecuteTrajectory(
        plan.trajectory(), request, goal->replace_execution(), interrupted,
        goal->replan_attempts(), [&](const auto& stopped, auto* path) {
          auto retry = request;
          *retry.pb.mutable_start_state() = stopped;
          plan = server_->Plan(retry);
          result->set_cartesian_fraction(plan.cartesian_fraction());
          if (!plan.success()) return plan.error_code();
          *path = plan.trajectory();
          return ErrorCode::SUCCESS;
        });
    if (code != ErrorCode::SUCCESS) {
      result->set_status(code == ErrorCode::PREEMPTED
                             ? ::autonomy::task::proto::CANCELED
                             : ::autonomy::task::proto::FAILED);
      result->set_error(ErrorCodeName(code));
      result->set_error_code(static_cast<int32_t>(code));
      if (!goal->replan_attempts() &&
          code != ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE) {
        FillTrajectory(plan.trajectory(), result.get());
      }
      action_server_->TerminateCurrent(result);
      return;
    }
  }

  feedback->set_status(::autonomy::task::proto::SUCCEEDED);
  feedback->set_progress(1.0f);
  action_server_->PublishFeedback(feedback);

  result->set_status(::autonomy::task::proto::SUCCEEDED);
  result->set_error_code(static_cast<int32_t>(ErrorCode::SUCCESS));
  FillTrajectory(plan.trajectory(), result.get());
  FillStatus(server_, result.get());
  action_server_->SucceededCurrent(result);
}

}  // namespace dispatch
}  // namespace automanip
