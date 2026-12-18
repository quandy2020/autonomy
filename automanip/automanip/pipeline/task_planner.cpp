// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/task_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <tuple>
#include <utility>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/model/pose_math.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

namespace automanip {
namespace planner {
namespace {

bool UpdateAttachments(const TaskStage& stage,
                       scene::SimplePlanningScene* scene) {
  for (const auto& id : stage.detach) {
    const auto before = scene->GetAttachedObjects().size();
    scene->DetachObject(id);
    if (scene->GetAttachedObjects().size() >= before) return false;
  }
  for (const auto& item : stage.attach) {
    const auto& id = item.object().id();
    if (id.empty() || item.link_name().empty()) return false;
    const auto world = scene->GetCollisionObjects();
    const auto found = std::find_if(world.begin(), world.end(),
                     [&](const auto& object) { return object.id() == id; });
    if (found == world.end()) return false;
    const auto tree = scene->GetLinkTree();
    automsgs::msgs::geometry_msgs::Pose link;
    if (!tree ||
        !tree->GetLinkPose(scene->GetCurrentState(), item.link_name(), &link))
      return false;
    auto attached = item;
    if (!scene::HasPrimitive(item.object()) && !scene::HasMesh(item.object())) {
      if (!scene::HasPrimitive(*found) && !scene::HasMesh(*found)) return false;
      *attached.mutable_object() = scene::TransformAttached(*found, model::InversePose(link));
    }
    scene->AttachObject(attached);
  }
  return scene->IsStateValid(scene->GetCurrentState());
}

}  // namespace

TaskPlan PlanStages(const std::vector<TaskStage>& stages,
                    const scene::SimplePlanningScene& initial,
                    const StagePlanner& solve, double timeout_seconds,
                    const std::function<bool()>& interrupted) {
  TaskPlan best;
  if (!solve || stages.empty() || stages.size() > 128 ||
      !std::isfinite(timeout_seconds) || timeout_seconds <= 0 ||
      std::any_of(stages.begin(), stages.end(), [](const auto& stage) {
        return stage.alternatives.empty();
      })) {
    best.code = ErrorCode::INVALID_GOAL_CONSTRAINTS;
    best.error = "Invalid task stages or planning budget";
    return best;
  }
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  const auto remaining = [&] {
    return timeout_seconds -
           std::chrono::duration<double>(Clock::now() - start).count();
  };
  std::size_t deepest_failure = 0;
  const auto fail = [&](std::size_t index, ErrorCode code,
                        const std::string& message) {
    if (!best.stages.empty() || index < deepest_failure) return;
    deepest_failure = index;
    best.code = code;
    best.error = "Stage " + std::to_string(index + 1) + ": " + message;
  };
  bool canceled = false;
  const auto stop = [&] {
    if (interrupted && interrupted()) canceled = true;
    return canceled || remaining() <= 0;
  };
  std::vector<proto::MotionPlanResponse> prefix;
  std::vector<std::size_t> indices;
  auto search = [&](auto&& self, const scene::SimplePlanningScene& parent,
                    double duration, double length) -> void {
    if (stop()) return;
    const std::size_t index = prefix.size();
    if (!best.stages.empty() && std::tie(duration, length) >=
                                    std::tie(best.duration, best.joint_length))
      return;
    if (index == stages.size()) {
      best.code = ErrorCode::SUCCESS;
      best.stages = prefix;
      best.choices = indices;
      best.duration = duration;
      best.joint_length = length;
      best.error.clear();
      return;
    }
    const auto& stage = stages[index];
    for (std::size_t choice = 0; choice < stage.alternatives.size(); ++choice) {
      if (stop()) return;
      auto branch = parent.Snapshot();
      auto request = stage.alternatives[choice];
      const auto state = branch->GetCurrentState();
      request.scene = branch;
      if (index || (!request.pb.start_state().position_size() &&
                    !request.pb.start_state().name_size()))
        *request.pb.mutable_start_state() = state;
      if (!request.pb.start_state().position_size()) {
        fail(index, ErrorCode::ROBOT_STATE_STALE,
             "Missing initial joint state");
        continue;
      }
      const double budget = remaining();
      if (budget <= 0) return;
      if (!std::isfinite(request.pb.planning_time()) ||
          request.pb.planning_time() <= 0 ||
          request.pb.planning_time() > budget)
        request.pb.set_planning_time(budget);
      ++best.attempts;
      auto response = solve(request, branch);
      if (stop()) return;
      const auto& path = response.trajectory();
      if (!response.success() || response.error_code() != ErrorCode::SUCCESS) {
        auto code = response.error_code();
        if (code == ErrorCode::SUCCESS ||
            code == ErrorCode::ERROR_CODE_UNSPECIFIED)
          code = ErrorCode::PLANNING_FAILED;
        fail(index, code,
             response.error().empty() ? "Planning failed" : response.error());
        continue;
      }
      std::string reason;
      if (!trajectory::ValidateTimedTrajectory(path, nullptr, &reason)) {
        fail(index, ErrorCode::INVALID_MOTION_PLAN, reason);
        continue;
      }
      const int last = path.points_size() - 1;
      const std::vector<std::string> names(path.joint_names().begin(),
                                           path.joint_names().end());
      auto start_state = request.pb.start_state();
      if (!start_state.name_size() &&
          start_state.position_size() == path.joint_names_size())
        for (const auto& name : names) start_state.add_name(name);
      const auto seed = GroupPositions(start_state, names);
      if (!seed.position_size()) {
        fail(index, ErrorCode::INVALID_ROBOT_STATE,
             "Missing trajectory start joints");
        continue;
      }
      bool connected = true;
      double travel = length;
      for (int i = 0; i <= last; ++i) {
        double distance = 0;
        for (int j = 0; j < path.joint_names_size(); ++j) {
          const double from =
              i ? path.points(i - 1).positions(j) : seed.position(j);
          distance = std::hypot(distance, path.points(i).positions(j) - from);
        }
        if (i == 0 && distance > 1e-6) connected = false;
        travel += distance;
      }
      if (!connected || !std::isfinite(travel)) {
        fail(index, ErrorCode::INVALID_MOTION_PLAN, "Disconnected trajectory");
        continue;
      }
      branch->SetCurrentState(
          WithOtherJointPositions(MakeJointStateFromPoint(path, last),
                                  WithOtherJointPositions(start_state, state)));
      if (!UpdateAttachments(stage, branch.get())) {
        fail(index, ErrorCode::INVALID_PLANNING_SCENE,
             "Invalid attachment or terminal state");
        continue;
      }
      const double elapsed =
          duration + GetTrajectoryPointTimeSeconds(path, last);
      prefix.push_back(std::move(response));
      indices.push_back(choice);
      self(self, *branch, elapsed, travel);
      indices.pop_back();
      prefix.pop_back();
    }
  };
  const auto root = initial.Snapshot();
  search(search, *root, 0, 0);
  if (canceled) {
    best.stages.clear();
    best.choices.clear();
    best.duration = best.joint_length = 0;
    best.code = ErrorCode::PREEMPTED;
    best.error = "Task planning canceled";
  } else if (best.stages.empty()) {
    if (remaining() <= 0) {
      best.code = ErrorCode::TIMED_OUT;
      best.error = "Task planning deadline exceeded";
    } else if (best.error.empty())
      best.error = "No connected stage sequence";
  }
  return best;
}

}  // namespace planner
}  // namespace automanip
