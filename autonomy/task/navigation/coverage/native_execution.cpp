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
 * @file native_execution.cpp
 * @brief Native complete-coverage native execution implementation.
 */

#include "autonomy/task/navigation/coverage/native_execution.hpp"

#include <algorithm>
#include <cmath>

#include "autonomy/task/navigation/coverage/obstacle_overlay.hpp"
#include "autonomy/task/navigation/coverage/path_segments.hpp"
namespace autonomy::task::coverage {
namespace {

constexpr double kArrivalDistanceMeters = 0.10;
constexpr double kArrivalYawRadians = 0.10;
constexpr std::chrono::milliseconds kMonitorInterval{250};
constexpr std::chrono::seconds kValidationTimeout{1};

}  // namespace

NativeExecution::NativeExecution(
    Configuration c, std::shared_ptr<CoverageServer> planner,
    navigation::NavigationClient::Ptr nav, NavigateAction::Goal goal,
    std::shared_ptr<common::MotionDispatchGate> gate, Tool tool,
    std::function<void(const ComputeAction::Result&)> plan_ready)
    : config_(std::move(c)),
      planner_(std::move(planner)),
      navigation_(std::move(nav)),
      goal_(std::move(goal)),
      gate_(std::move(gate)),
      tool_(std::move(tool)),
      plan_ready_(std::move(plan_ready)) {}
BT::NodeStatus NativeExecution::Fail(proto::ErrorCode error,
                                     const std::string& message) {
  error_ = error;
  message_ = message;
  Cancel();
  return BT::NodeStatus::FAILURE;
}
BT::NodeStatus NativeExecution::Compute() {
  if (computed_)
    return error_ == proto::NONE ? BT::NodeStatus::SUCCESS
                                 : BT::NodeStatus::FAILURE;
  computed_ = true;
  if (!gate_ || !gate_->PermitValid())
    return Fail(proto::CANCELED, "Coverage movement permit revoked");
  if (goal_.has_braking_deceleration() &&
      (!std::isfinite(goal_.braking_deceleration()) ||
       goal_.braking_deceleration() <= 0.0)) {
    return Fail(proto::INVALID_REQUEST, "Braking deceleration must be finite and positive");
  }
  if (goal_.recover_observed_gaps() &&
      (!goal_.track_work() || !goal_.dynamic_replanning() ||
       !goal_.request().generate_regions() || !goal_.request().has_map() ||
       !goal_.request().enable_supplemental_pass())) {
    return Fail(proto::INVALID_REQUEST,
                "Observed recovery requires map regions, tracking, dynamic "
                "replanning and supplemental coverage");
  }
  if (goal_.defer_blocked_work() &&
      (!goal_.dynamic_replanning() || !goal_.request().generate_regions() ||
       !goal_.request().has_map())) {
    return Fail(proto::INVALID_REQUEST,
                "Deferred work requires dynamic replanning and map regions");
  }
  if (goal_.track_work() && (!goal_.tool_required() || !tool_)) {
    return Fail(proto::INVALID_REQUEST, "Work tracking requires tool acknowledgement");
  }
  if (goal_.request().has_coordinates_in_cartesian_frame() &&
      !goal_.request().coordinates_in_cartesian_frame())
    return Fail(proto::INVALID_REQUEST,
                "Navigation requires Cartesian coordinates");
  plan_ = planner_->Compute(goal_.request(),
                            [this] { return !gate_->PermitValid(); });
  if (plan_.error_code() != proto::NONE)
    return Fail(plan_.error_code(), plan_.error_msg());
  try {
    segments_ = BuildSegments(plan_, config_.max_transport_poses,
                              config_.controller_supports_reverse, config_.merge_speed_segments);
    if (goal_.track_work()) {
      F2CCells target;
      target.ImportFromWkt(plan_.field_wkt());
      const double width = ToolWidth(goal_.request(), config_);
      trace_.InitializeGrid(target, width);
    }
    if (goal_.save_progress() || goal_.resume_from_checkpoint()) {
      checkpoint_.emplace();
      index_ = checkpoint_->Open(config_, goal_, plan_, segments_.size());
      deferred_ = checkpoint_->Deferred();
      for (const auto id : deferred_) {
        if (!segments_[id].work || segments_[id].backward) {
          throw RequestException("Checkpoint deferred a non-forward work segment");
        }
      }
      if (index_ < segments_.size() && goal_.track_work()) {
        auto& segment = segments_[CurrentIndex()];
        const double width = ToolWidth(goal_.request(), config_);
        for (const auto& interval : checkpoint_->RestoredPrefixes()) {
          const double cut = TrimObservedPrefix(
              &segment, interval, 0, std::min(0.05, 0.25 * width));
          if (cut <= 0.0) break;
          segment.observed_prefix += cut;
        }
      }
    }
  } catch (const CoverageException& e) {
    return Fail(proto::CONTROLLER_UNSUPPORTED, e.what());
  } catch (const std::exception& e) {
    return Fail(proto::INVALID_REQUEST, e.what());
  }
  size_t deferred_index = 0;
  const size_t primary_count = segments_.size() - deferred_.size();
  for (size_t i = 0; i < segments_.size(); ++i) {
    const auto& segment = segments_[i];
    total_length_ += segment.length + segment.observed_prefix;
    const bool deferred = deferred_index < deferred_.size() &&
                          deferred_[deferred_index] == i;
    const size_t order = deferred ? primary_count + deferred_index
                                  : i - deferred_index;
    if (deferred) ++deferred_index;
    if (order >= index_) {
      remaining_length_ += segment.length;
    } else if (segment.work) {
      completed_work_distance_ += segment.length;
    }
  }
  if (plan_ready_) plan_ready_(plan_);
  return BT::NodeStatus::SUCCESS;
}

const f2c::CoverageGrid* NativeExecution::UpdateCoverageGrid() {
  if (!trace_.Grid()) return nullptr;
  const auto& path = trace_.Path();
  constexpr double kSnapshotIntervalMeters = 1.0;
  if (checkpoint_ && trace_.Distance() - snapshot_distance_ >= kSnapshotIntervalMeters) {
    checkpoint_->Snapshot(path, saved_states_, CanRestorePrefix(), false);
    snapshot_distance_ = trace_.Distance();
  }
  return trace_.Grid();
}

bool NativeExecution::CanRestorePrefix() const {
  return checkpoint_ && !recovering_ && !resuming_deferred_ &&
         !nonprefix_dispatch_ && index_ < segments_.size() &&
         deferred_ == checkpoint_->Deferred() && CurrentSegment().work &&
         dispatch_trace_start_ == saved_states_ &&
         trace_.Breaks() == dispatch_breaks_;
}

void NativeExecution::FlushObservations() {
  if (checkpoint_ && goal_.track_work()) {
    checkpoint_->Snapshot(trace_.Path(), saved_states_, CanRestorePrefix(),
                          true);
  }
}

void NativeExecution::ProbeDeferredWork() {
  if (recovering_ || deferred_.empty() ||
      index_ >= segments_.size() - deferred_.size())
    return;
  const auto& path = segments_[deferred_.front()].path;
  deferred_check_ = navigation_->ValidatePathAsync(
      path, /*strict_validation=*/true, /*check_from_start=*/true);
  deferred_deadline_ = std::chrono::steady_clock::now() + kValidationTimeout;
}

BT::NodeStatus NativeExecution::PollDeferredWork() {
  using namespace std::chrono;
  if (canceled_->load() || !gate_->PermitValid() || gate_->HasFault()) {
    return Fail(proto::CANCELED, "Deferred work check revoked");
  }
  if (steady_clock::now() < deferred_deadline_) {
    if (deferred_check_.wait_for(seconds(0)) != std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    std::shared_ptr<WorkObstruction::Reply> reply;
    try {
      reply = deferred_check_.get();
    } catch (const std::future_error&) {
      // A lost advisory reply never authorizes work. The primary segment
      // still goes through its own mandatory pre-dispatch validation.
      deferred_check_ = {};
      return BT::NodeStatus::RUNNING;
    }
    const auto& path = segments_[deferred_.front()].path;
    if (reply && reply->is_valid() &&
        WorkObstruction::IsConsistent(*reply, path.poses_size())) {
      resuming_deferred_ = true;
      need_return_ = true;
    }
  }
  deferred_check_ = {};
  return BT::NodeStatus::RUNNING;
}

void NativeExecution::ResumePrimaryRoute() {
  resuming_deferred_ = false;
  detour_.clear();
  detour_index_ = 0;
  repositioning_ = false;
  need_return_ = true;
  blocked_ = false;
  obstruction_.Clear();
}

bool NativeExecution::PrepareDetour(const Segment& segment) {
  if (!approached_ || segment.backward || !detour_.empty()) return false;
  if (segment.transit && !segment.work) {
    return StartTransfer(segment.path.poses(segment.path.poses_size() - 1),
                         TransferPurpose::kTransit);
  }
  const size_t original = index_ + deferred_.size();
  if (recovering_ || !goal_.defer_blocked_work() || !segment.work ||
      original + 1 >= segments_.size() || &segment != &segments_[original]) {
    return false;
  }
  lookahead_index_ = original;
  pending_deferrals_ = 1;
  lookahead_deadline_ = std::chrono::steady_clock::now() + kValidationTimeout;
  return ProbeNextWork() || StartDeferral(1);
}

bool NativeExecution::ProbeNextWork() {
  const auto next = lookahead_index_ + pending_deferrals_;
  if (std::chrono::steady_clock::now() >= lookahead_deadline_ ||
      !WorkSpatialIndex::CanProbeNext(segments_, next - 1, affected_work_)) {
    return false;
  }
  lookahead_ = navigation_->ValidatePathAsync(segments_[next].path,
                                              /*strict_validation=*/true,
                                              /*check_from_start=*/true);
  return lookahead_.valid();
}

bool NativeExecution::StartDeferral(std::size_t count) {
  const auto target = lookahead_index_ + count;
  if (target >= segments_.size() || segments_[target].path.poses_size() == 0 ||
      !StartTransfer(segments_[target].path.poses(0),
                     TransferPurpose::kDefer)) {
    return false;
  }
  pending_deferrals_ = count;
  return true;
}

BT::NodeStatus NativeExecution::PollWorkLookahead() {
  using namespace std::chrono;
  if (canceled_->load() || !gate_->PermitValid() || gate_->HasFault() ||
      index_ >= segments_.size() || CurrentIndex() != lookahead_index_) {
    lookahead_ = {};
    return Fail(proto::CANCELED, "Coverage lookahead no longer authorized");
  }
  const auto next = lookahead_index_ + pending_deferrals_;
  if (steady_clock::now() < lookahead_deadline_) {
    if (lookahead_.wait_for(seconds(0)) != std::future_status::ready) {
      return BT::NodeStatus::RUNNING;
    }
    const auto reply = lookahead_.get();
    if (reply && WorkSpatialIndex::EntryBlocked(
                     *reply, segments_[next].path.poses_size())) {
      ++pending_deferrals_;
      if (ProbeNextWork()) return BT::NodeStatus::RUNNING;
    }
  }
  // Unconfirmed chunks remain on the primary route. Clear even a timed-out
  // future before polling the transfer on the next tick.
  lookahead_ = {};
  if (!StartDeferral(pending_deferrals_) &&
      (pending_deferrals_ == 1 || !StartDeferral(1))) {
    ScheduleBlockedRetry();
  }
  return BT::NodeStatus::RUNNING;
}

const MapConnector& NativeExecution::ExecutionMap() {
  const auto& request = goal_.request();
  if (!map_) {
    const int threshold = request.map().occupied_threshold();
    const double radius = request.has_robot_radius() ? request.robot_radius()
                                                     : config_.robot_radius;
    const auto overlay = BuildObstacleOverlay(request);
    map_.emplace(overlay ? *overlay : request.map(),
                 MapConnector::Options(threshold > 0 ? threshold : 65, radius));
  }
  return *map_;
}

bool NativeExecution::PathWithinMap(const NavPath& path) {
  const auto& request = goal_.request();
  if (!request.generate_regions() || !request.has_map()) return true;
  return path.poses_size() > 0 && !ExecutionMap().FirstBlockedPose(path);
}

bool NativeExecution::StartTransfer(
    const automsgs::msgs::geometry_msgs::PoseStamped& target,
    TransferPurpose purpose) {
  const auto& request = goal_.request();
  if (transfer_.valid() || canceled_->load() || !navigation_->IsPlanningReady() ||
      (purpose != TransferPurpose::kApproach &&
       (!request.generate_regions() || !request.has_map()))) {
    return false;
  }
  transfer_index_ = CurrentIndex();
  transfer_purpose_ = purpose;
  // Allow the client's 3 s acceptance and 1.5 s result windows plus scheduling.
  transfer_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  transfer_ = std::async(std::launch::async,
      [client = navigation_, target, planner = config_.planner_id,
       canceled = canceled_, deadline = transfer_deadline_,
       max_poses = config_.max_transport_poses] {
        TransferResult result;
        const auto stopped = [&] {
          return canceled->load() || std::chrono::steady_clock::now() >= deadline;
        };
        NavPath path;
        result.success = client->ComputePathToPose(
            target, planner, path, nullptr, &result.error, stopped);
        if (result.success) {
          result.parts = BuildTransferSegments(path, target, max_poses, stopped);
        }
        return result;
      });
  return true;
}

BT::NodeStatus NativeExecution::PollTransfer() {
  using namespace std::chrono;
  if (canceled_->load() || !gate_->PermitValid() || gate_->HasFault() ||
      index_ >= segments_.size() || transfer_index_ != CurrentIndex()) {
    return Fail(proto::CANCELED, "Coverage transfer no longer authorized");
  }
  if (steady_clock::now() >= transfer_deadline_) {
    return Fail(proto::TIMEOUT, "Coverage transfer planning timed out");
  }
  if (transfer_.wait_for(seconds(0)) != std::future_status::ready) {
    return BT::NodeStatus::RUNNING;
  }
  auto result = transfer_.get();
  const bool approach = transfer_purpose_ == TransferPurpose::kApproach;
  bool valid = !result.parts.empty();
  for (const auto& part : result.parts) {
    if (steady_clock::now() >= transfer_deadline_) {
      return Fail(proto::TIMEOUT, "Coverage transfer expired during map validation");
    }
    if (!PathWithinMap(part.path)) {
      valid = false;
      break;
    }
  }
  if (!valid) {
    if (resuming_deferred_) {
      ResumePrimaryRoute();
      return BT::NodeStatus::RUNNING;
    }
    if (approach) {
      return result.success
                 ? Fail(proto::INVALID_REQUEST, "Invalid coverage approach path")
                 : Fail(proto::SEND_GOAL_FAILURE, "Cannot reach coverage start: " + result.error);
    }
    if (transfer_purpose_ == TransferPurpose::kDefer &&
        pending_deferrals_ > 1 && StartDeferral(1)) {
      return BT::NodeStatus::RUNNING;
    }
    if (transfer_purpose_ == TransferPurpose::kSuffix) {
      pending_suffix_.reset();
      obstruction_.Failed(steady_clock::now());
      if (PrepareDetour(CurrentSegment())) return BT::NodeStatus::RUNNING;
    }
    ScheduleBlockedRetry();
    return BT::NodeStatus::RUNNING;
  }

  if (steady_clock::now() >= transfer_deadline_) {
    return Fail(proto::TIMEOUT, "Coverage transfer expired during validation");
  }
  if (canceled_->load() || !gate_->PermitValid() || gate_->HasFault()) {
    return Fail(proto::CANCELED, "Coverage transfer permit revoked");
  }
  if (approach) {
    approach_ = std::move(result.parts);
    approach_planned_ = true;
    return BT::NodeStatus::RUNNING;
  }
  // The regular Follow path still requires fresh dynamic validation per chunk.
  if (transfer_purpose_ == TransferPurpose::kDefer) {
    obstruction_.Clear();
    // Preserve original order for CurrentIndex() and checkpoint replay.
    deferred_.reserve(deferred_.size() + pending_deferrals_);
    for (std::size_t offset = 0; offset < pending_deferrals_; ++offset) {
      deferred_.push_back(transfer_index_ + offset);
    }
    pending_deferrals_ = 0;
  } else if (transfer_purpose_ == TransferPurpose::kSuffix) {
    work_suffix_ = std::move(pending_suffix_);
    pending_suffix_.reset();
  } else if (transfer_purpose_ == TransferPurpose::kReturn) {
    need_return_ = false;
  }
  affected_work_.clear();
  detour_ = std::move(result.parts);
  detour_index_ = 0;
  repositioning_ = transfer_purpose_ != TransferPurpose::kTransit;
  blocked_ = false;
  return BT::NodeStatus::RUNNING;
}

void NativeExecution::AbandonSuffix() {
  obstruction_.Failed(std::chrono::steady_clock::now());
  work_suffix_.reset();
  detour_.clear();
  detour_index_ = 0;
  repositioning_ = false;
  need_return_ = true;
}

void NativeExecution::ScheduleBlockedRetry() {
  blocked_ = true;
  retry_at_ = std::chrono::steady_clock::now() + std::chrono::seconds(retry_seconds_);
  retry_seconds_ = std::min(4, 2 * retry_seconds_);
}

BT::NodeStatus NativeExecution::ValidateSegment(const Segment& segment) {
  using namespace std::chrono;
  const auto now = steady_clock::now();
  if (now < (sent_ ? next_monitor_ : retry_at_)) return BT::NodeStatus::RUNNING;
  if (!validation_.valid()) {
    validation_ = navigation_->ValidatePathAsync(
        segment.path, /*strict_validation=*/true, /*check_from_start=*/!sent_);
    validation_started_ = now;
    if (!validation_.valid()) {
      return Fail(proto::SEND_GOAL_FAILURE, "Cannot request current path validation");
    }
  }
  if (now - validation_started_ > kValidationTimeout) {
    return Fail(proto::TIMEOUT, "Current path validation timed out");
  }
  if (validation_.wait_for(seconds(0)) != std::future_status::ready) {
    return BT::NodeStatus::RUNNING;
  }
  const auto result = validation_.get();
  validation_ = {};
  if (!result) return Fail(proto::SEND_GOAL_FAILURE, "Empty validation result");
  if (!result->strict_validation_performed()) {
    return Fail(proto::SEND_GOAL_FAILURE, "Strict coverage validation unavailable");
  }
  if (!WorkObstruction::IsConsistent(*result, segment.path.poses_size())) {
    return Fail(proto::SEND_GOAL_FAILURE, "Inconsistent blocked pose indices");
  }
  affected_work_.clear();
  blocked_ = !result->is_valid();
  if (!sent_) {
    if (!blocked_) {
      if (approached_ && detour_.empty() && !work_prefix_ && !work_suffix_) {
        obstruction_.Clear();
      }
      return BT::NodeStatus::SUCCESS;
    }
    if (resuming_deferred_) return BT::NodeStatus::RUNNING;
    if (work_prefix_ || work_suffix_) {
      // Its separate validation failed. Re-evaluate the original route next.
      ScheduleBlockedRetry();
      return BT::NodeStatus::RUNNING;
    }
    if (approached_ && detour_.empty() && goal_.request().generate_regions() &&
        goal_.request().has_map()) {
      const double radius = goal_.request().has_robot_radius()
                                ? goal_.request().robot_radius()
                                : config_.robot_radius;
      const double clearance = std::max(radius, 0.5 * config_.robot_width);
      if (!recovering_ && segment.work) {
        if (!work_index_) work_index_.emplace(segments_);
        work_index_->Query(segment.path, *result, clearance, affected_work_);
      }
      double setback = clearance;
      if (goal_.has_braking_deceleration()) {
        const double speed = std::abs(segment.velocity);
        if (!std::isfinite(speed)) {
          return Fail(proto::INVALID_REQUEST, "Nonfinite work speed");
        }
        // Reserve one monitor interval plus one validation timeout, then brake.
        constexpr double kResponseSeconds =
            duration<double>(kMonitorInterval + kValidationTimeout).count();
        setback += kResponseSeconds * speed +
                   speed * speed / (2.0 * goal_.braking_deceleration());
      }
      const int first = result->invalid_pose_indices(0);
      const int last = result->invalid_pose_indices(result->invalid_pose_indices_size() - 1);
      work_prefix_ = ClearWorkPrefix(segment, first, setback);
      if (work_prefix_) {
        obstruction_.Clear();
        blocked_ = false;
        return BT::NodeStatus::RUNNING;
      }
      if (goal_.defer_blocked_work() && segment.work && !segment.backward &&
          !recovering_ && segment.completed_suffix == 0.0) {
        const auto decision = obstruction_.Observe(CurrentIndex(), *result, now);
        if (decision == WorkObstruction::Decision::kConfirm) {
          ScheduleBlockedRetry();
          return BT::NodeStatus::RUNNING;
        }
        if (decision == WorkObstruction::Decision::kTryBypass) {
          auto suffix = ClearWorkSuffix(segment, last, clearance);
          if (suffix && StartTransfer(suffix->path.poses(0), TransferPurpose::kSuffix)) {
            pending_suffix_ = std::move(suffix);
            return BT::NodeStatus::RUNNING;
          }
          if (suffix) obstruction_.Failed(steady_clock::now());
        }
      }
    }
    if (!PrepareDetour(segment)) ScheduleBlockedRetry();
    return BT::NodeStatus::RUNNING;
  }
  if (!blocked_) {
    next_monitor_ = now + kMonitorInterval;
    return BT::NodeStatus::RUNNING;
  }

  // Cancel this goal only. The gate retains ownership until the controller
  // confirms a terminal result, even after the local session has been reset.
  motion_.Cancel(navigation_->follow_path_client());
  sent_ = false;
  blocked_ = true;
  if (tool_ && !tool_(false, 0)) {
    return Fail(proto::TOOL_FAILURE, "Tool shutdown failed during obstacle stop");
  }
  if (!approached_ || !goal_.request().generate_regions() ||
      !goal_.request().has_map()) {
    return Fail(proto::SEND_GOAL_FAILURE, "Active path blocked outside map coverage");
  }
  stopping_for_obstacle_ = true;
  stop_deadline_ = steady_clock::now() + seconds(3);
  return BT::NodeStatus::RUNNING;
}

BT::NodeStatus NativeExecution::Follow(const Segment& segment) {
  if (!gate_->PermitValid())
    return Fail(proto::CANCELED, "Coverage motion permit revoked");
  auto& client = navigation_->follow_path_client();
  if (!sent_) {
    if (!client.ActionServerIsReady()) {
      validation_ = {};
      return BT::NodeStatus::RUNNING;
    }
    if (goal_.dynamic_replanning()) {
      const auto checked = ValidateSegment(segment);
      if (checked != BT::NodeStatus::SUCCESS) return checked;
    }
    if (tool_ && !tool_(segment.work, segment.velocity))
      return Fail(proto::TOOL_FAILURE, "Tool command was not acknowledged");
    automsgs::actions::FollowPathAction::Goal request;
    *request.mutable_path() = segment.path;
    // Live approach and bypass segments have no planned speed profile.
    request.set_max_linear_speed(segment.velocity > 0.0
                                     ? std::min(segment.velocity, config_.cruise_speed)
                                     : config_.cruise_speed);
    if (config_.max_linear_accel > 0.0) {
      request.set_max_linear_accel(config_.max_linear_accel);
    }
    if (config_.max_angular_accel > 0.0) {
      request.set_max_angular_accel(config_.max_angular_accel);
    }
    if (config_.max_angular_speed > 0.0) {
      request.set_max_angular_speed(config_.max_angular_speed);
    }
    if (config_.max_lateral_accel > 0.0) {
      request.set_max_lateral_accel(config_.max_lateral_accel);
    }
    request.set_controller_id(goal_.controller_id().empty()
                                  ? config_.controller_id
                                  : goal_.controller_id());
    if (!motion_.Begin(client, request, gate_))
      return Fail(proto::CANCELED, "Coverage send admission revoked");
    nonprefix_dispatch_ = work_suffix_.has_value() || resuming_deferred_;
    dispatch_trace_start_ = trace_.Path().size();
    dispatch_breaks_ = trace_.Breaks();
    next_monitor_ = std::chrono::steady_clock::now() + kMonitorInterval;
    sent_ = true;
  }
  auto status =
      motion_.Tick([this] { return !gate_->PermitValid(); }, [](const auto&) {},
                   [this](int, const auto& msg) {
                     error_ = proto::INTERNAL_F2C_ERROR;
                     message_ = msg;
                   });
  if (status == BT::NodeStatus::RUNNING && goal_.dynamic_replanning() &&
      motion_.has_goal_handle()) {
    return ValidateSegment(segment);
  }
  if (status != BT::NodeStatus::RUNNING) {
    validation_ = {};
    sent_ = false;
    if (tool_ && !tool_(false, 0) && status == BT::NodeStatus::SUCCESS) {
      return Fail(proto::TOOL_FAILURE, "Tool shutdown was not acknowledged");
    }
  }
  return status;
}
BT::NodeStatus NativeExecution::NavigateToStart() {
  if (canceled_->load() || !gate_->PermitValid()) {
    return Fail(proto::CANCELED, "Coverage approach canceled");
  }
  if (approached_) return BT::NodeStatus::SUCCESS;
  if (index_ >= segments_.size() ||
      (!goal_.navigate_to_start() && !goal_.resume_from_checkpoint())) {
    approached_ = true;
    return BT::NodeStatus::SUCCESS;
  }
  if (transfer_.valid()) return PollTransfer();
  if (!approach_planned_ || approach_index_ >= approach_.size()) {
    // A retained request pose describes the original task. Always use live
    // localization or a newly planned approach to the first unfinished chunk.
    const auto& target = CurrentSegment().path.poses(0);
    if (navigation_->IsGoalReached(target, kArrivalDistanceMeters,
                                   kArrivalYawRadians)) {
      approached_ = true;
      return BT::NodeStatus::SUCCESS;
    }
    if (approach_planned_) {
      return Fail(proto::SEND_GOAL_FAILURE,
                  "Coverage start pose not confirmed");
    }
    StartTransfer(target, TransferPurpose::kApproach);
    return BT::NodeStatus::RUNNING;
  }
  const auto status = Follow(approach_[approach_index_]);
  if (status == BT::NodeStatus::SUCCESS) {
    ++approach_index_;
    return BT::NodeStatus::RUNNING;
  }
  return status;
}
F2CSwaths NativeExecution::GapCandidates(const F2CCells& target,
                                          const F2CCells& uncovered) {
  const auto& request = goal_.request();
  const double radius = request.has_robot_radius() ? request.robot_radius()
                                                   : config_.robot_radius;
  const double width = ToolWidth(request, config_);
  const double inset = std::max(radius, 0.5 * config_.robot_width);
  const double min_area = request.has_min_gap_area() ? request.min_gap_area() : 0.01;
  const auto strips = f2c::GenerateGapSwaths(
      uncovered, target.buffer(-inset), width, min_area);
  F2CSwaths candidates;
  if (strips.size() == 0) return candidates;
  const auto& map = ExecutionMap();
  for (const auto& strip : strips) {
    if (strip.NumPoints() < 2 || !std::isfinite(strip.Length()) ||
        strip.Length() <= 1e-6) continue;
    bool clear = true;
    for (int i = 1; i < static_cast<int>(strip.NumPoints()); ++i) {
      const auto a = strip.GetPoint(i - 1);
      const auto b = strip.GetPoint(i);
      if (!map.SegmentFree({a.GetX(), a.GetY()}, {b.GetX(), b.GetY()})) {
        clear = false;
        break;
      }
    }
    if (clear) candidates.emplace_back(strip);
  }
  return candidates;
}

BT::NodeStatus NativeExecution::FinishPass() {
  if (recovering_ || !goal_.recover_observed_gaps()) return BT::NodeStatus::SUCCESS;
  if (!gate_->PermitValid()) return Fail(proto::CANCELED, "Recovery permit revoked");
  try {
    const auto& current = trace_.Path();
    const auto prior = PriorWork();
    if (!current.size() && !prior.size()) {
      return Fail(proto::INVALID_REQUEST, "No measured work for recovery");
    }
    F2CCells target;
    target.ImportFromWkt(plan_.field_wkt());
    const double width = ToolWidth(goal_.request(), config_);
    auto remaining = f2c::EvaluateCoverage(target, current, width).uncovered;
    if (prior.size() && !remaining.IsEmpty()) {
      remaining = f2c::EvaluateCoverage(remaining, prior, width).uncovered;
    }
    if (remaining.IsEmpty()) return BT::NodeStatus::SUCCESS;
    const auto& frame = plan_.nav_path().header().frame_id();
    if (frame.empty() || frame != plan_.coverage_path().frame_id()) {
      return Fail(proto::INVALID_REQUEST, "Inconsistent recovery planning frame");
    }
    auto chunks = BuildRecoverySegments(
        GapCandidates(target, remaining),
        current.size() ? current.AtEnd() : prior.AtEnd(), frame, config_, &remaining);
    if (chunks.empty()) return BT::NodeStatus::SUCCESS;

    // The primary manifest and deferred IDs remain immutable on disk.
    primary_completed_ = index_;
    recovering_ = true;
    deferred_.clear();
    obstruction_.Clear();
    work_index_.reset();
    affected_work_.clear();
    segments_ = std::move(chunks);
    index_ = 0;
    need_return_ = true;
    remaining_length_ = 0.0;
    for (const auto& chunk : segments_) remaining_length_ += chunk.length;
    total_length_ += remaining_length_;
    return BT::NodeStatus::RUNNING;
  } catch (const std::exception& error) {
    return Fail(proto::UNKNOWN, std::string("Cannot plan measured recovery: ") +
                                    error.what());
  }
}

BT::NodeStatus NativeExecution::FollowCoverage() {
  if (!computed_ || error_ != proto::NONE) {
    return Fail(proto::INVALID_REQUEST, "Coverage plan is not ready");
  }
  if (deferred_check_.valid()) return PollDeferredWork();
  if (lookahead_.valid()) return PollWorkLookahead();
  if (transfer_.valid()) return PollTransfer();
  if (index_ >= segments_.size()) return FinishPass();
  if (goal_.resume_from_checkpoint() && !approached_) {
    return Fail(proto::INVALID_REQUEST, "Resume requires a validated approach");
  }
  auto& segment = segments_[CurrentIndex()];
  if (stopping_for_obstacle_) {
    if (gate_->HasFault() || std::chrono::steady_clock::now() >= stop_deadline_) {
      return Fail(proto::TIMEOUT, "Obstacle stop lacks terminal motion evidence");
    }
    if (!gate_->Drained()) return BT::NodeStatus::RUNNING;
    stopping_for_obstacle_ = false;
    if (work_suffix_) {
      AbandonSuffix();
    } else if (detour_.empty() && goal_.track_work() && segment.work &&
        trace_.Breaks() == dispatch_breaks_) {
      const double width = ToolWidth(goal_.request(), config_);
      const double cut = TrimObservedPrefix(&segment, trace_.Path(),
                                            dispatch_trace_start_,
                                            std::min(0.05, 0.25 * width));
      remaining_length_ = std::max(0.0, remaining_length_ - cut);
      segment.observed_prefix += cut;
      if (cut > 0.0) obstruction_.Clear();
    }
    if (resuming_deferred_) {
      ResumePrimaryRoute();
      return BT::NodeStatus::RUNNING;
    }
    detour_.clear();
    detour_index_ = 0;
    repositioning_ = false;
    need_return_ = true;
    work_prefix_.reset();
    ScheduleBlockedRetry();
  }
  if (need_return_) {
    if (!gate_->PermitValid()) return Fail(proto::CANCELED, "Motion permit revoked");
    if (std::chrono::steady_clock::now() < retry_at_) return BT::NodeStatus::RUNNING;
    const auto& target = (work_suffix_ ? *work_suffix_ : segment).path.poses(0);
    if (!navigation_->IsGoalReached(target, kArrivalDistanceMeters,
                                    kArrivalYawRadians)) {
      // A suffix already had one complete transfer. If it missed its target,
      // fall back to the original work instead of looping between approaches.
      if (work_suffix_ || !StartTransfer(target, TransferPurpose::kReturn)) {
        if (resuming_deferred_) {
          ResumePrimaryRoute();
          return BT::NodeStatus::RUNNING;
        }
        if (work_suffix_) AbandonSuffix();
        ScheduleBlockedRetry();
      }
      return BT::NodeStatus::RUNNING;
    }
    need_return_ = false;
  }
  const bool rerouting = detour_index_ < detour_.size();
  const bool following_prefix = work_prefix_.has_value();
  const bool following_suffix = work_suffix_.has_value();
  const auto& work = following_prefix ? *work_prefix_ :
                     following_suffix ? *work_suffix_ : segment;
  const auto& active = rerouting ? detour_[detour_index_] : work;
  const auto status = Follow(active);
  const bool waiting_for_retry =
      status == BT::NodeStatus::RUNNING && blocked_ && !sent_ &&
      !stopping_for_obstacle_ && !validation_.valid();
  if (resuming_deferred_ && waiting_for_retry) {
    ResumePrimaryRoute();
    return BT::NodeStatus::RUNNING;
  }
  if (waiting_for_retry && rerouting && repositioning_ && !following_suffix) {
    // Do not poll a stale tool-off connector forever. The next attempt plans
    // from the live pose to the same pending work, preserving its cursor.
    detour_.clear();
    detour_index_ = 0;
    repositioning_ = false;
    need_return_ = true;
    return BT::NodeStatus::RUNNING;
  }
  if ((following_prefix || following_suffix) && waiting_for_retry) {
    work_prefix_.reset();
    if (following_suffix) AbandonSuffix();
    return BT::NodeStatus::RUNNING;
  }
  if (status == BT::NodeStatus::SUCCESS) {
    retry_seconds_ = 1;
    if (!rerouting) obstruction_.Clear();
    if (following_prefix) {
      // Keep the shared boundary pose. Only the suffix can commit this chunk.
      segment.path.mutable_poses()->DeleteSubrange(0, active.path.poses_size() - 1);
      segment.length -= active.length;
      segment.observed_prefix += active.length;
      remaining_length_ = std::max(0.0, remaining_length_ - active.length);
      work_prefix_.reset();
      need_return_ = true;
      return BT::NodeStatus::RUNNING;
    }
    if (rerouting) {
      if (++detour_index_ < detour_.size()) return BT::NodeStatus::RUNNING;
      detour_.clear();
      detour_index_ = 0;
      if (repositioning_) {
        repositioning_ = false;
        // Controller success alone does not establish the required tool pose.
        if (resuming_deferred_) {
          if (!navigation_->IsGoalReached(segment.path.poses(0),
                                          kArrivalDistanceMeters,
                                          kArrivalYawRadians)) {
            ResumePrimaryRoute();
          }
        } else {
          // Reuse the return check before dispatching primary or suffix work.
          need_return_ = true;
        }
        return BT::NodeStatus::RUNNING;
      }
    }
    if (following_suffix) {
      // The gap still belongs to the original cursor. Keep its far boundary
      // and withhold all distance credit until the gap itself succeeds.
      const int first_removed =
          segment.path.poses_size() - active.path.poses_size() + 1;
      segment.path.mutable_poses()->DeleteSubrange(
          first_removed, active.path.poses_size() - 1);
      segment.completed_suffix = active.length;
      segment.length -= active.length;
      remaining_length_ = std::max(0.0, remaining_length_ - active.length);
      work_suffix_.reset();
      need_return_ = true;
      return BT::NodeStatus::RUNNING;
    }
    const bool resumed_front = resuming_deferred_;
    if (checkpoint_) {
      try {
        if (recovering_) {
          FlushObservations();
        } else {
          if (resumed_front) {
            const std::vector<size_t> pending(deferred_.begin() + 1,
                                              deferred_.end());
            checkpoint_->Commit(index_ + 1, &trace_.Path(), saved_states_,
                                pending, true);
          } else {
            checkpoint_->Commit(index_ + 1, &trace_.Path(), saved_states_,
                                deferred_);
          }
          trace_.EndInterval();
          saved_states_ = trace_.Path().size();
        }
      } catch (const std::exception& error) {
        return Fail(
            proto::UNKNOWN,
            std::string("Cannot commit coverage progress: ") + error.what());
      }
    }
    if (resumed_front) {
      resuming_deferred_ = false;
      deferred_.erase(deferred_.begin());
    }
    remaining_length_ = std::max(0.0, remaining_length_ - segment.length);
    if (segment.work) {
      completed_work_distance_ +=
          segment.length + segment.observed_prefix + segment.completed_suffix;
    }
    ++index_;
    if (index_ >= segments_.size()) return FinishPass();
    need_return_ = resumed_front || segment.completed_suffix > 0.0 ||
                   CurrentSegment().requires_approach ||
                   index_ >= segments_.size() - deferred_.size();
    if (!resumed_front) ProbeDeferredWork();
    return BT::NodeStatus::RUNNING;
  }
  return status;
}
void NativeExecution::Cancel() {
  canceled_->store(true);
  if (gate_) gate_->Revoke();
  if (navigation_) motion_.Cancel(navigation_->follow_path_client());
  if (tool_) tool_(false, 0);
}
double NativeExecution::DistanceRemaining() const {
  if (index_ >= segments_.size()) return 0.0;
  if (sent_ && approached_ && detour_.empty()) {
    automsgs::actions::FollowPathAction::Feedback feedback;
    if (motion_.TryGetFeedback(&feedback) &&
        std::isfinite(feedback.distance_to_goal()) &&
        feedback.distance_to_goal() >= 0.0) {
      const auto& active = work_prefix_ ? *work_prefix_ :
                           work_suffix_ ? *work_suffix_ : CurrentSegment();
      const double travelled = std::max(0.0, active.length - feedback.distance_to_goal());
      return std::max(0.0, remaining_length_ - travelled);
    }
  }
  return remaining_length_;
}
double NativeExecution::ProgressValue() const {
  return total_length_ > 0 ? 1 - DistanceRemaining() / total_length_ : 0;
}

}  // namespace autonomy::task::coverage
