// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/task_planner.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <future>
#include <tuple>
#include <utility>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

namespace automanip {
namespace planner {
namespace {

bool ReleaseMatches(const TaskStage& stage, const MotionPlanRequest& request,
                    const scene::SimplePlanningScene& branch) {
  if (!stage.release_pose) return true;
  if (stage.detach.size() != 1) return false;
  for (const auto& object : branch.GetCollisionObjects()) {
    if (object.id() == stage.detach.front())
      return kinematics::PoseWithinTolerance(
          request, scene::GetObjectPose(object), *stage.release_pose);
  }
  return false;
}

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
    if (!scene::HasPrimitive(item.object()) && !scene::HasMesh(item.object())) {
      if (!scene->TransferObject(item, true, scene->GetCurrentState(),
                                 scene->CollisionRevision()))
        return false;
      continue;
    }
    const auto world = scene->GetCollisionObjects();
    if (std::none_of(world.begin(), world.end(),
                     [&](const auto& object) { return object.id() == id; }))
      return false;
    const auto tree = scene->GetLinkTree();
    automsgs::msgs::geometry_msgs::Pose link;
    if (!tree ||
        !tree->GetLinkPose(scene->GetCurrentState(), item.link_name(), &link))
      return false;
    scene->AttachObject(item);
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
  for (std::size_t i = 0; i < stages.size(); ++i) {
    const auto match = stages[i].match_stage;
    if (match && (*match >= i || stages[*match].alternatives.size() !=
                                     stages[i].alternatives.size())) {
      best.code = ErrorCode::INVALID_GOAL_CONSTRAINTS;
      best.error =
          "Invalid alternative binding at stage " + std::to_string(i + 1);
      return best;
    }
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
    const auto first = stage.match_stage ? indices[*stage.match_stage] : 0;
    const auto end = stage.match_stage ? first + 1 : stage.alternatives.size();
    for (std::size_t choice = first; choice < end; ++choice) {
      if (stop()) return;
      auto branch = parent.Snapshot();
      for (const auto& [link, object] : stage.temporary_contacts)
        branch->SetAllowedCollision(link, object, true);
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
      if (!stage.goal_link.empty()) {
        const auto tree = branch->GetLinkTree();
        automsgs::msgs::geometry_msgs::Pose actual;
        if (!tree || !request.pb.has_goal_pose() ||
            !tree->GetLinkPose(branch->GetCurrentState(), stage.goal_link,
                               &actual) ||
            !kinematics::PoseWithinTolerance(request, actual,
                                             request.pb.goal_pose())) {
          fail(index, ErrorCode::INVALID_MOTION_PLAN,
               "Stage endpoint misses the requested tip pose");
          continue;
        }
      }
      if (!UpdateAttachments(stage, branch.get())) {
        fail(index, ErrorCode::INVALID_PLANNING_SCENE,
             "Invalid attachment or terminal state");
        continue;
      }
      if (!ReleaseMatches(stage, request, *branch)) {
        fail(index, ErrorCode::INVALID_MOTION_PLAN,
             "Released object outside pose tolerance");
        continue;
      }
      if (!stage.temporary_contacts.empty()) {
        branch->SetAllowedCollisionMatrix(parent.GetAllowedCollisionMatrix());
        if (index + 1 == stages.size() &&
            !branch->IsStateValid(branch->GetCurrentState())) {
          fail(index, ErrorCode::GOAL_IN_COLLISION,
               "Final state requires temporary contact");
          continue;
        }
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

TaskPlan PlanParallel(const MotionPlanRequest& request,
                      const std::vector<std::string>& planner_ids,
                      const scene::SimplePlanningScene& initial,
                      const StagePlanner& solve, double timeout_seconds,
                      const std::function<bool()>& interrupted,
                      bool first_success) {
  using Clock = std::chrono::steady_clock;
  const auto started = Clock::now();
  const auto remaining = [started, timeout_seconds] {
    return timeout_seconds -
           std::chrono::duration<double>(Clock::now() - started).count();
  };
  TaskPlan best;
  if (!solve || planner_ids.empty() || !std::isfinite(timeout_seconds) ||
      timeout_seconds <= 0 ||
      std::any_of(planner_ids.begin(), planner_ids.end(),
                  [](const auto& id) { return id.empty(); })) {
    best.code = ErrorCode::INVALID_GOAL_CONSTRAINTS;
    best.error = "Invalid parallel planners or planning budget";
    return best;
  }

  const auto frozen = initial.Snapshot();
  const auto count = planner_ids.size();
  std::vector<TaskPlan> results(count);
  std::atomic<std::size_t> next{0};
  std::atomic<std::size_t> winner{count};
  auto cancel = std::make_shared<std::atomic<bool>>(false);
  const auto stop = [cancel, remaining] {
    return cancel->load() || remaining() <= 0;
  };
  const auto worker = [&] {
    while (!stop()) {
      const auto i = next.fetch_add(1);
      if (i >= count) return;
      auto& result = results[i];
      try {
        TaskStage stage;
        auto& candidate = stage.alternatives.emplace_back(request);
        candidate.pb.set_planner_id(planner_ids[i]);
        candidate.stop_requested = stop;
        const double budget = remaining();
        if (budget <= 0) return;
        result = PlanStages({stage}, *frozen, solve, budget, stop);
        if (result.code == ErrorCode::SUCCESS && remaining() <= 0) {
          result.stages.clear();
          result.choices.clear();
          result.code = ErrorCode::TIMED_OUT;
        }
        if (first_success && result.code == ErrorCode::SUCCESS) {
          auto none = count;
          if (winner.compare_exchange_strong(none, i)) cancel->store(true);
        }
      } catch (const std::exception& e) {
        result.attempts = 1;
        result.error = e.what();
      } catch (...) {
        result.attempts = 1;
        result.error = "Unknown planner exception";
      }
    }
  };

  bool canceled = false;
  const auto poll = [&] {
    if (!canceled &&
        (request.StopRequested() || (interrupted && interrupted()))) {
      canceled = true;
      cancel->store(true);
    }
  };
  std::vector<std::future<void>> jobs;
  try {
    poll();
    for (std::size_t i = 0; i < std::min<std::size_t>(4, count) && !stop(); ++i)
      jobs.emplace_back(std::async(std::launch::async, worker));
    for (auto& job : jobs) {
      while (job.wait_for(std::chrono::milliseconds(2)) !=
             std::future_status::ready)
        poll();
      job.get();
    }
    poll();
  } catch (const std::exception& e) {
    cancel->store(true);
    best.error = e.what();
    return best;
  }
  std::size_t attempts = 0;
  std::size_t chosen = winner.load();
  for (std::size_t i = 0; i < count; ++i) {
    const auto& result = results[i];
    attempts += result.attempts;
    if (result.code != ErrorCode::SUCCESS) {
      if (best.error.empty() && !result.error.empty()) {
        best.code = result.code;
        best.error = planner_ids[i] + ": " + result.error;
      }
      continue;
    }
    if (!first_success &&
        (chosen == count ||
         std::tie(result.duration, result.joint_length) <
             std::tie(results[chosen].duration, results[chosen].joint_length)))
      chosen = i;
  }
  if (canceled) {
    best.code = ErrorCode::PREEMPTED;
    best.error = "Parallel planning canceled";
  } else if (chosen != count) {
    best = std::move(results[chosen]);
    best.choices.front() = chosen;
  } else if (remaining() <= 0) {
    best.code = ErrorCode::TIMED_OUT;
    best.error = "Parallel planning deadline exceeded";
  } else if (best.error.empty()) {
    best.error = "No successful pipeline";
  }
  best.attempts = attempts;
  return best;
}

}  // namespace planner
}  // namespace automanip
