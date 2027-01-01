/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file coverage_navigator.cpp
 * @brief Native complete-coverage coverage navigator implementation.
 */

#include "autonomy/task/navigation/coverage/coverage_navigator.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include <automsgs/msgs/time_utils.hpp>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/task/navigation/coverage/work_trace.hpp"
#include "autonomy/transform/buffer.hpp"

#include <filesystem>
#include <optional>
#include <thread>

namespace autonomy::task::coverage {
namespace {
using automsgs::msgs::builtin_interfaces::TimeDifferenceNanoseconds;
using automsgs::msgs::builtin_interfaces::TimeToNanoseconds;

/**
 * @brief Sample only fresh transforms received after work dispatch.
 * @param[in] frame Cartesian planning frame.
 * @param[in] speed_limit Nominal maximum speed for jump rejection.
 * @param[in,out] trace Observations from this invocation only.
 * @param[out] feedback Current pose when a valid transform exists.
 */
void SampleWorkPose(const std::string& frame, double speed_limit,
                    WorkTrace* trace, NavigateAction::Feedback* feedback) {
  auto* buffer = ::autonomy::transform::Buffer::Instance();
  if (!buffer || frame.empty()) {
    trace->MissingPose();
    return;
  }
  try {
    const auto transform = buffer->lookupTransform(
        frame, "base_link", automsgs::msgs::builtin_interfaces::ZeroTime(), 0.0f);
    const auto now = automsgs::msgs::builtin_interfaces::Now();
    const auto& stamp = transform.header().stamp();
    const int64_t age_ns = TimeDifferenceNanoseconds(now, stamp);
    constexpr int64_t kFutureToleranceNs = 10'000'000;
    constexpr int64_t kMaximumAgeNs = 500'000'000;
    const auto& position = transform.transform().translation();
    if (stamp.sec() <= 0 || now.sec() <= 0 || stamp.nanosec() >= 1000000000U ||
        age_ns < -kFutureToleranceNs || age_ns > kMaximumAgeNs ||
        !std::isfinite(position.x()) || !std::isfinite(position.y())) {
      trace->MissingPose();
      return;
    }
    auto* pose = feedback->mutable_current_pose();
    *pose->mutable_header() = transform.header();
    pose->mutable_pose()->mutable_position()->set_x(position.x());
    pose->mutable_pose()->mutable_position()->set_y(position.y());
    *pose->mutable_pose()->mutable_orientation() = transform.transform().rotation();
    const auto time_ns = static_cast<int64_t>(TimeToNanoseconds(stamp));
    trace->Observe({position.x(), position.y()}, time_ns, speed_limit);
  } catch (const std::exception&) {
    trace->MissingPose();
  }
}

}  // namespace

CoverageNavigator::CoverageNavigator(Configuration c,
                                     std::shared_ptr<CoverageServer> planner,
                                     navigation::NavigationClient::Ptr nav)
    : config_(std::move(c)),
      planner_(std::move(planner)),
      navigation_(std::move(nav)) {}
automsgs::msgs::vehicle_msgs::RobotTaskType CoverageNavigator::GetTaskType()
    const {
  return automsgs::msgs::vehicle_msgs::ROBOT_TASK_COVERAGE;
}
TaskLifecycle CoverageNavigator::GetLifecycle() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return lifecycle_;
}
bool CoverageNavigator::Initialize(
    const ::autonomy::task::proto::TaskServerOptions& options) {
  if (executing_ || !MotionDrained()) return false;
  stopping_ = false;
  canceling_ = false;
  tree_file_ = std::string(AUTONOMY_COVERAGE_DEFAULT_TREE);
  const auto installed =
      std::filesystem::path(options.config_directory()) /
      "task/navigation/coverage/navigate_complete_coverage.xml";
  if (std::filesystem::exists(installed)) tree_file_ = installed.string();
  return std::filesystem::exists(tree_file_);
}
void CoverageNavigator::SetMotionAdmission(
    common::MotionAdmission::Factory factory) {
  std::lock_guard<std::mutex> lock(mutex_);
  admission_ = std::move(factory);
}
bool CoverageNavigator::MotionDrained() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return !executing_ && (!gate_ || gate_->Drained());
}
bool CoverageNavigator::Cancel() {
  canceling_ = true;
  std::shared_ptr<common::MotionDispatchGate> gate;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gate = gate_;
  }
  if (gate) gate->Revoke();
  return true;
}
void CoverageNavigator::Shutdown() {
  stopping_ = true;
  Cancel();
}
// Restarting partly completed tool work needs an explicit continuation plan, so
// pause is rejected.
bool CoverageNavigator::Pause() { return false; }
bool CoverageNavigator::Resume() { return false; }
::autonomy::task::proto::ActiveTaskSnapshot CoverageNavigator::GetSnapshot()
    const {
  std::lock_guard<std::mutex> lock(mutex_);
  ::autonomy::task::proto::ActiveTaskSnapshot s;
  s.set_task_type(GetTaskType());
  s.set_task_status(ToRobotTaskStatus(lifecycle_));
  s.set_task_id(task_id_);
  s.set_client_id(client_id_);
  s.set_progress(progress_);
  return s;
}
void CoverageNavigator::Execute(
    const std::shared_ptr<ActionEndpoint<NavigateAction>::Handle>& handle,
    const CancelChecker& cancel, NativeExecution::Tool tool,
    std::function<void(const ComputeAction::Result&)> plan_ready) {
  const auto began = std::chrono::steady_clock::now();
  auto result = std::make_shared<NavigateAction::Result>();
  const auto goal = *handle->GetGoal();
  common::MotionAdmission::Factory factory;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    factory = admission_;
  }
  auto admission = factory ? factory() : nullptr;
  if (!admission || !admission->Valid() || stopping_) {
    result->set_error_code(proto::MOTION_BUSY);
    result->set_error_msg("Coverage has no scheduler movement admission");
    handle->Abort(result);
    return;
  }
  canceling_ = false;
  const auto permit = admission->PermitQuery();
  auto gate =
      std::make_shared<common::MotionDispatchGate>([this, permit, cancel] {
        return !stopping_ && !canceling_ && (!cancel || !cancel()) && permit &&
               permit();
      });
  if (!gate->Enable()) {
    admission->Complete(false);
    result->set_error_code(proto::MOTION_BUSY);
    handle->Abort(result);
    return;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gate_ = gate;
    lifecycle_ = TaskLifecycle::kRunning;
    task_id_ = goal.task_id();
    client_id_ = goal.client_id();
    progress_ = 0;
    executing_ = true;
  }
  admission->Complete(true);
  auto execution = std::make_shared<NativeExecution>(
      config_, planner_, navigation_, goal, gate, std::move(tool),
      std::move(plan_ready));
  const double timeout =
      goal.has_timeout_sec() ? goal.timeout_sec() : config_.navigation_timeout;
  BT::NodeStatus status = BT::NodeStatus::FAILURE;
  auto& trace = execution->Trace();
  std::optional<uint32_t> observed_segment;
  try {
    if (!std::isfinite(timeout) || timeout <= 0)
      throw RequestException("Navigation timeout must be positive and finite");
    BT::BehaviorTreeFactory bt;
    RegisterCoverageNodes(bt);
    auto board = BT::Blackboard::create();
    board->set<std::shared_ptr<Execution>>(kExecutionBlackboard, execution);
    auto tree = bt.createTreeFromFile(
        goal.behavior_tree().empty() ? tree_file_ : goal.behavior_tree(),
        board);
    for (;;) {
      if (stopping_ || canceling_ || (cancel && cancel())) {
        result->set_error_code(proto::CANCELED);
        result->set_error_msg("Coverage canceled");
        break;
      }
      const double elapsed = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now() - began)
                                 .count();
      if (elapsed >= timeout) {
        result->set_error_code(proto::TIMEOUT);
        result->set_error_msg("Coverage navigation timeout");
        break;
      }
      if (!gate->PermitValid()) {
        result->set_error_code(proto::CANCELED);
        result->set_error_msg("Scheduler movement permit revoked");
        break;
      }
      status = tree.tickOnce();
      auto feedback = std::make_shared<NavigateAction::Feedback>();
      if (goal.track_work()) {
        if (execution->IsWorking()) {
          if (observed_segment != execution->CompletedSegments()) {
            const auto now = automsgs::msgs::builtin_interfaces::Now();
            trace.BeginInterval(static_cast<int64_t>(TimeToNanoseconds(now)));
            observed_segment = execution->CompletedSegments();
          }
          SampleWorkPose(execution->Plan().nav_path().header().frame_id(),
                         config_.cruise_speed, &trace, feedback.get());
        } else {
          trace.EndInterval();
          observed_segment.reset();
        }
        if (const auto* grid = execution->UpdateCoverageGrid()) {
          feedback->set_estimated_covered_area(grid->CoveredArea());
          feedback->set_coverage_grid_resolution(grid->Resolution());
        }
        feedback->set_observed_work_distance(trace.Distance());
        feedback->set_work_trace_breaks(trace.Breaks());
      }
      feedback->set_navigation_time(elapsed);
      feedback->set_completed_segments(execution->CompletedSegments());
      feedback->set_pending_deferred_segments(execution->PendingDeferredSegments());
      feedback->set_completed_work_distance(execution->CompletedWorkDistance());
      feedback->set_distance_remaining(execution->DistanceRemaining());
      feedback->set_progress(execution->ProgressValue());
      feedback->set_estimated_time_remaining(feedback->distance_remaining() /
                                             config_.cruise_speed);
      feedback->set_stage(status != BT::NodeStatus::RUNNING ? "terminal" :
                          execution->WaitingForClearance() ? "blocked" :
                          execution->Recovering() ? "recovery" : "coverage");
      if (status == BT::NodeStatus::RUNNING && execution->WaitingForClearance()) {
        for (const auto id : execution->AffectedWorkCandidates()) {
          feedback->add_affected_work_candidates(static_cast<uint32_t>(id));
        }
      }
      handle->PublishFeedback(feedback);
      {
        std::lock_guard<std::mutex> lock(mutex_);
        progress_ = feedback->progress();
      }
      if (status != BT::NodeStatus::RUNNING) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    tree.haltTree();
    if (result->error_code() == proto::NONE &&
        status != BT::NodeStatus::SUCCESS) {
      result->set_error_code(execution->Error() == proto::NONE
                                 ? proto::UNKNOWN
                                 : execution->Error());
      result->set_error_msg(execution->ErrorMessage());
    }
  } catch (const std::exception& error) {
    result->set_error_code(proto::UNKNOWN);
    result->set_error_msg(error.what());
  }
  execution->Cancel();
  if (!gate->WaitForDrain(std::chrono::seconds(3))) {
    result->set_error_code(proto::TIMEOUT);
    result->set_error_msg(
        "Coverage cancellation lacks terminal movement evidence");
  }
  try {
    execution->FlushObservations();
  } catch (const std::exception& error) {
    if (result->error_code() == proto::NONE) result->set_error_code(proto::UNKNOWN);
    result->set_error_msg(result->error_msg() +
                          " Failed to save observations: " + error.what());
  }
  result->set_navigation_time(
      std::chrono::duration<double>(std::chrono::steady_clock::now() - began)
          .count());
  if (goal.track_work()) {
    result->set_observed_work_distance(trace.Distance());
    result->set_work_trace_breaks(trace.Breaks());
    try {
      F2CCells target;
      target.ImportFromWkt(execution->Plan().field_wkt());
      if (target.IsEmpty()) {
        throw RequestException("Missing observed coverage target");
      }
      const double width = ToolWidth(goal.request(), config_);
      auto report = f2c::EvaluateCoverage(target, trace.Path(), width);
      if (trace.Path().size() > 0) {
        result->set_observed_covered_area(report.covered_area);
      }
      const auto prior = execution->PriorWork();
      if (prior.size() == 0 && trace.Path().size() == 0) {
        throw RequestException("No continuous acknowledged work samples");
      }
      // Subtract historical footprints only from the current residual.
      if (prior.size() > 0 && !report.uncovered.IsEmpty()) {
        auto history = f2c::EvaluateCoverage(report.uncovered, prior, width);
        report.covered_area += history.covered_area;
        report.uncovered = std::move(history.uncovered);
      }
      result->set_cumulative_observed_area(report.covered_area);
      result->set_remaining_work_wkt(report.uncovered.ExportToWkt());

      // Observations already use world coordinates. Keep the original work
      // boundary as the centre constraint so narrow gaps remain reachable.
      const auto& request = goal.request();
      if (request.generate_regions() && request.has_map() &&
          request.enable_supplemental_pass() && !report.uncovered.IsEmpty() &&
          result->error_code() == proto::NONE) {
        const auto candidates = execution->GapCandidates(target, report.uncovered);
        F2CField field(target);
        field.SetRefPoint(F2CPoint(0.0, 0.0));
        proto::PathComponents components;
        ExportSwaths(candidates, field, execution->Plan().coverage_path().frame_id(),
                     true, false, components);
        result->mutable_observed_gap_candidates()->Swap(&components);
      }
    } catch (const std::exception& error) {
      result->set_observation_error(error.what());
    }
  }
  result->set_completed_segments(execution->CompletedSegments());
  result->set_completed_recovery_segments(execution->CompletedRecoverySegments());
  result->set_completed_work_distance(execution->CompletedWorkDistance());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    lifecycle_ = result->error_code() == proto::NONE ? TaskLifecycle::kSucceeded
                 : result->error_code() == proto::CANCELED
                     ? TaskLifecycle::kCanceled
                     : TaskLifecycle::kFailed;
    executing_ = false;
  }
  if (handle->IsCanceling())
    handle->Canceled(result);
  else if (result->error_code() == proto::NONE)
    handle->Succeed(result);
  else
    handle->Abort(result);
}
}  // namespace autonomy::task::coverage
