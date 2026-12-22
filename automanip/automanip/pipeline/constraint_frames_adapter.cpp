/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/pipeline/constraint_frames_adapter.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/pipeline/start_state_utils.hpp"
#include <automsgs/msgs/moveit_msgs/constraints.pb.h>
#include <google/protobuf/repeated_ptr_field.h>

namespace automanip {
namespace planner {
namespace {

bool SameFrame(const std::string& a, const std::string& b) {
  return a.empty() || b.empty() || a == b;
}

std::string PlanningFrame(const MotionPlanRequest& request) {
  if (!request.pb.planning_frame().empty()) return request.pb.planning_frame();
  const auto& ws = request.pb.workspace_parameters().header().frame_id();
  if (!ws.empty()) return ws;
  if (request.model && !request.pb.group().empty()) {
    const auto* group = request.model->GetJointModelGroup(request.pb.group());
    if (group && !group->base_frame().empty()) return group->base_frame();
  }
  return {};
}

bool LookupFramePose(const MotionPlanRequest& request,
                     const std::string& frame,
                     automsgs::msgs::geometry_msgs::Pose* pose) {
  if (!pose) return false;
  const auto it = request.frame_poses.find(frame);
  if (it != request.frame_poses.end()) {
    *pose = it->second;
    return true;
  }
  if (!request.link_tree) return false;
  const auto start = OverlayStartState(request);
  return request.link_tree->GetLinkPose(start, frame, pose);
}

void TransformPose(const automsgs::msgs::geometry_msgs::Pose& frame_T,
                   automsgs::msgs::geometry_msgs::Pose* pose) {
  if (!pose) return;
  *pose = model::ComposePoses(frame_T, *pose);
}

bool TransformPosition(MotionPlanRequest* request, const std::string& planning,
                       automsgs::msgs::moveit_msgs::PositionConstraint* c,
                       std::string* error) {
  const std::string frame =
      !c->header().frame_id().empty()
          ? c->header().frame_id()
          : (c->target().has_header() ? c->target().header().frame_id() : "");
  if (!SameFrame(frame, planning)) {
    automsgs::msgs::geometry_msgs::Pose frame_T;
    if (!LookupFramePose(*request, frame, &frame_T)) {
      *error = "Unknown constraint frame '" + frame + "' (no Autolink TF / FK)";
      return false;
    }
    if (c->has_target()) TransformPose(frame_T, c->mutable_target()->mutable_pose());
    auto* region = c->mutable_constraint_region();
    for (int i = 0; i < region->primitive_poses_size(); ++i)
      TransformPose(frame_T, region->mutable_primitive_poses(i));
    for (int i = 0; i < region->mesh_poses_size(); ++i)
      TransformPose(frame_T, region->mutable_mesh_poses(i));
  }
  if (!planning.empty()) {
    c->mutable_header()->set_frame_id(planning);
    if (c->has_target()) c->mutable_target()->mutable_header()->set_frame_id(planning);
  }
  return true;
}

bool TransformOrientation(MotionPlanRequest* request,
                          const std::string& planning,
                          automsgs::msgs::moveit_msgs::OrientationConstraint* c,
                          std::string* error) {
  const std::string frame =
      !c->header().frame_id().empty()
          ? c->header().frame_id()
          : (c->target().has_header() ? c->target().header().frame_id() : "");
  if (!SameFrame(frame, planning)) {
    automsgs::msgs::geometry_msgs::Pose frame_T;
    if (!LookupFramePose(*request, frame, &frame_T)) {
      *error = "Unknown constraint frame '" + frame + "' (no Autolink TF / FK)";
      return false;
    }
    if (c->has_target()) TransformPose(frame_T, c->mutable_target()->mutable_pose());
    if (c->has_orientation()) {
      automsgs::msgs::geometry_msgs::Pose rot = model::IdentityPose();
      *rot.mutable_orientation() = c->orientation();
      TransformPose(frame_T, &rot);
      *c->mutable_orientation() = rot.orientation();
    }
  }
  if (!planning.empty()) {
    c->mutable_header()->set_frame_id(planning);
    if (c->has_target()) c->mutable_target()->mutable_header()->set_frame_id(planning);
  }
  return true;
}

bool TransformSet(MotionPlanRequest* request, const std::string& planning,
                  google::protobuf::RepeatedPtrField<
                      automsgs::msgs::moveit_msgs::PositionConstraint>* pos,
                  google::protobuf::RepeatedPtrField<
                      automsgs::msgs::moveit_msgs::OrientationConstraint>* ori,
                  std::string* error) {
  if (pos) {
    for (int i = 0; i < pos->size(); ++i) {
      if (!TransformPosition(request, planning, pos->Mutable(i), error))
        return false;
    }
  }
  if (ori) {
    for (int i = 0; i < ori->size(); ++i) {
      if (!TransformOrientation(request, planning, ori->Mutable(i), error))
        return false;
    }
  }
  return true;
}

}  // namespace

bool ResolveConstraintFramesAdapter::Adapt(
    MotionPlanRequest* request,
    ::automanip::proto::MotionPlanResponse* response) const {
  if (!request) return true;
  const std::string planning = PlanningFrame(*request);
  if (request->pb.planning_frame().empty() && !planning.empty())
    request->pb.set_planning_frame(planning);
  std::string error;
  if (!TransformSet(request, planning, request->pb.mutable_position_constraints(),
                    request->pb.mutable_orientation_constraints(), &error)) {
    if (response) {
      response->set_success(false);
      response->set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
      response->set_error(error);
    }
    return false;
  }
  for (int i = 0; i < request->pb.goal_constraints_size(); ++i) {
    auto* goal = request->pb.mutable_goal_constraints(i);
    if (!TransformSet(request, planning, goal->mutable_position_constraints(),
                      goal->mutable_orientation_constraints(), &error)) {
      if (response) {
        response->set_success(false);
        response->set_error_code(ErrorCode::INVALID_GOAL_CONSTRAINTS);
        response->set_error(error);
      }
      return false;
    }
  }
  return true;
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(ResolveConstraintFramesAdapter,
                                        PlanningRequestAdapter);

}  // namespace planner
}  // namespace automanip
