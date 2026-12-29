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

#include "autonomy/task/navigation/coverage/path_segments.hpp"
namespace autonomy::task::coverage {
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
                              config_.controller_supports_reverse);
    if (goal_.save_progress() || goal_.resume_from_checkpoint()) {
      checkpoint_.emplace();
      index_ = checkpoint_->Open(config_, goal_, plan_, segments_.size());
    }
  } catch (const CoverageException& e) {
    return Fail(proto::CONTROLLER_UNSUPPORTED, e.what());
  } catch (const std::exception& e) {
    return Fail(proto::INVALID_REQUEST, e.what());
  }
  for (size_t i = 0; i < segments_.size(); ++i) {
    const auto& segment = segments_[i];
    total_length_ += segment.length;
    if (i >= index_) {
      remaining_length_ += segment.length;
    } else if (segment.work) {
      completed_work_distance_ += segment.length;
    }
  }
  if (plan_ready_) plan_ready_(plan_);
  return BT::NodeStatus::SUCCESS;
}
BT::NodeStatus NativeExecution::Follow(const Segment& segment) {
  if (!gate_->PermitValid())
    return Fail(proto::CANCELED, "Coverage motion permit revoked");
  auto& client = navigation_->follow_path_client();
  if (!sent_) {
    if (!client.ActionServerIsReady()) return BT::NodeStatus::RUNNING;
    if (tool_ && !tool_(segment.work, segment.velocity))
      return Fail(proto::TOOL_FAILURE, "Tool command was not acknowledged");
    automsgs::actions::FollowPathAction::Goal request;
    *request.mutable_path() = segment.path;
    request.set_controller_id(goal_.controller_id().empty()
                                  ? config_.controller_id
                                  : goal_.controller_id());
    if (!motion_.Begin(client, request, gate_))
      return Fail(proto::CANCELED, "Coverage send admission revoked");
    sent_ = true;
  }
  auto status =
      motion_.Tick([this] { return !gate_->PermitValid(); }, [](const auto&) {},
                   [this](int, const auto& msg) {
                     error_ = proto::INTERNAL_F2C_ERROR;
                     message_ = msg;
                   });
  if (status != BT::NodeStatus::RUNNING) {
    sent_ = false;
    if (tool_ && !tool_(false, 0) && status == BT::NodeStatus::SUCCESS) {
      return Fail(proto::TOOL_FAILURE, "Tool shutdown was not acknowledged");
    }
  }
  return status;
}
BT::NodeStatus NativeExecution::NavigateToStart() {
  if (approached_) return BT::NodeStatus::SUCCESS;
  if (index_ >= segments_.size() ||
      (!goal_.navigate_to_start() && !goal_.resume_from_checkpoint())) {
    approached_ = true;
    return BT::NodeStatus::SUCCESS;
  }
  if (!approach_planned_) {
    // A retained request pose describes the original task. Always use live
    // localization or a newly planned approach to the first unfinished chunk.
    const auto& target = segments_[index_].path.poses(0);
    if (navigation_->IsGoalReached(target, 0.10, 0.10)) {
      approached_ = true;
      return BT::NodeStatus::SUCCESS;
    }
    if (!navigation_->IsPlanningReady()) return BT::NodeStatus::RUNNING;
    NavPath path;
    int error = 0;
    std::string message;
    if (!navigation_->ComputePathToPose(target, config_.planner_id, path,
                                        &error, &message)) {
      return Fail(proto::SEND_GOAL_FAILURE,
                  "Cannot reach coverage start: " + message);
    }
    if (path.poses_size() < 2 ||
        path.header().frame_id() != target.header().frame_id()) {
      return Fail(proto::INVALID_REQUEST, "Invalid coverage approach path");
    }
    const auto& end = path.poses(path.poses_size() - 1).pose().position();
    const auto& start = target.pose().position();
    const double gap = std::hypot(end.x() - start.x(), end.y() - start.y());
    if (!std::isfinite(gap) || gap > 0.10) {
      return Fail(proto::INVALID_REQUEST, "Approach misses coverage start");
    }
    Segment segment;
    segment.path.mutable_header()->CopyFrom(path.header());
    for (int i = 0; i < path.poses_size(); ++i) {
      *segment.path.add_poses() = path.poses(i);
      if (i > 0) {
        const auto& a = path.poses(i - 1).pose().position();
        const auto& b = path.poses(i).pose().position();
        segment.length += std::hypot(b.x() - a.x(), b.y() - a.y());
      }
      if (segment.path.poses_size() ==
              static_cast<int>(config_.max_transport_poses) ||
          i + 1 == path.poses_size()) {
        if (segment.path.poses_size() > 1) approach_.push_back(segment);
        segment = Segment();
        segment.path.mutable_header()->CopyFrom(path.header());
        *segment.path.add_poses() = path.poses(i);
      }
    }
    approach_planned_ = true;
  }
  if (approach_index_ >= approach_.size()) {
    approached_ = true;
    return BT::NodeStatus::SUCCESS;
  }
  const auto status = Follow(approach_[approach_index_]);
  if (status == BT::NodeStatus::SUCCESS) {
    ++approach_index_;
    return BT::NodeStatus::RUNNING;
  }
  return status;
}
BT::NodeStatus NativeExecution::FollowCoverage() {
  if (!computed_ || error_ != proto::NONE) {
    return Fail(proto::INVALID_REQUEST, "Coverage plan is not ready");
  }
  if (index_ >= segments_.size()) return BT::NodeStatus::SUCCESS;
  if (goal_.resume_from_checkpoint() && !approached_) {
    return Fail(proto::INVALID_REQUEST, "Resume requires a validated approach");
  }
  const auto& segment = segments_[index_];
  const auto status = Follow(segment);
  if (status == BT::NodeStatus::SUCCESS) {
    if (checkpoint_) {
      try {
        checkpoint_->Commit(index_ + 1);
      } catch (const std::exception& error) {
        return Fail(proto::UNKNOWN,
                    std::string("Cannot commit coverage progress: ") + error.what());
      }
    }
    remaining_length_ = std::max(0.0, remaining_length_ - segment.length);
    if (segment.work) {
      completed_work_distance_ += segment.length;
    }
    ++index_;
    return index_ >= segments_.size() ? BT::NodeStatus::SUCCESS
                                      : BT::NodeStatus::RUNNING;
  }
  return status;
}
void NativeExecution::Cancel() {
  if (gate_) gate_->Revoke();
  if (navigation_) motion_.Cancel(navigation_->follow_path_client());
  if (tool_) tool_(false, 0);
}
double NativeExecution::DistanceRemaining() const {
  if (index_ >= segments_.size()) return 0.0;
  if (sent_ && approached_) {
    automsgs::actions::FollowPathAction::Feedback feedback;
    if (motion_.TryGetFeedback(&feedback) &&
        std::isfinite(feedback.distance_to_goal()) &&
        feedback.distance_to_goal() >= 0.0) {
      const double travelled = std::max(
          0.0, segments_[index_].length - feedback.distance_to_goal());
      return std::max(0.0, remaining_length_ - travelled);
    }
  }
  return remaining_length_;
}
double NativeExecution::ProgressValue() const {
  return total_length_ > 0 ? 1 - DistanceRemaining() / total_length_ : 0;
}

}  // namespace autonomy::task::coverage
