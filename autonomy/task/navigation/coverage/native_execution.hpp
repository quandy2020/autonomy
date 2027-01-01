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
 * @file native_execution.hpp
 * @brief NativeExecution coverage execution contract.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_NATIVE_EXECUTION_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_NATIVE_EXECUTION_HPP_

#include <atomic>
#include <chrono>
#include <future>
#include <optional>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/task/navigation/action_session.hpp"
#include "autonomy/task/navigation/coverage/map_connector.hpp"
#include "autonomy/task/navigation/coverage/coverage_checkpoint.hpp"
#include "autonomy/task/navigation/coverage/coverage_server.hpp"
#include "autonomy/task/navigation/coverage/execution.hpp"
#include "autonomy/task/navigation/coverage/segment.hpp"
#include "autonomy/task/navigation/coverage/work_obstruction.hpp"
#include "autonomy/task/navigation/coverage/work_spatial_index.hpp"
#include "autonomy/task/navigation/coverage/work_trace.hpp"
#include "autonomy/task/navigation/navigation_client.hpp"
namespace autonomy::task::coverage {
/**
 * @brief NativeExecution execution lifecycle and task actions.
 */
class NativeExecution : public Execution {
 public:
  using Tool = std::function<bool(bool, double)>;
  NativeExecution(
      Configuration, std::shared_ptr<CoverageServer>,
      navigation::NavigationClient::Ptr, NavigateAction::Goal,
      std::shared_ptr<common::MotionDispatchGate>, Tool,
      std::function<void(const ComputeAction::Result&)> plan_ready = {});
  /**
   * @brief Execute the requested coverage planning pipeline.
   */
  BT::NodeStatus Compute() override;
  /** @brief Reach the first coverage pose through the native navigation
   * planner. */
  BT::NodeStatus NavigateToStart() override;
  /** @brief Advance only after the current coverage segment terminates
   * successfully. */
  BT::NodeStatus FollowCoverage() override;
  /**
   * @brief Revoke further dispatch and request goal-specific cancellation.
   */
  void Cancel() override;
  /**
   * @brief Return remaining metres, using fresh feedback on the active segment.
   */
  double DistanceRemaining() const;
  /**
   * @brief Return completed coverage distance as a fraction.
   */
  double ProgressValue() const;
  /**
   * @brief Return the number of successful coverage segments.
   */
  uint32_t CompletedSegments() const {
    return static_cast<uint32_t>(primary_completed_ + index_);
  }
  /// Additional successful chunks outside the original checkpoint manifest.
  uint32_t CompletedRecoverySegments() const {
    return recovering_ ? static_cast<uint32_t>(index_) : 0;
  }
  /// Whether the optional measured recovery pass has started.
  bool Recovering() const { return recovering_; }

  /// Generate straight strips inside the original inflated map and exclusions.
  F2CSwaths GapCandidates(const F2CCells& target, const F2CCells& uncovered);
  /// Work segments still owed, including the current retry if applicable.
  uint32_t PendingDeferredSegments() const {
    return static_cast<uint32_t>(std::min(deferred_.size(), segments_.size() - index_));
  }
  /// True only after tool acknowledgement and action acceptance for a work leg.
  bool IsWorking() const {
    return goal_.tool_required() && tool_ && approached_ && sent_ &&
           index_ < segments_.size() && detour_.empty() && CurrentSegment().work &&
           motion_.has_goal_handle();
  }
  /// Current invocation observations, updated by the navigator tick thread.
  WorkTrace& Trace() { return trace_; }

  /**
   * @brief Schedule a distance-based snapshot and return live coverage.
   * @return Current invocation estimate, or nullptr before tracked planning.
   */
  const f2c::CoverageGrid* UpdateCoverageGrid();

  /// Persist new observations after motion stops, including canceled work.
  void FlushObservations();
  /**
   * @brief Check every path leg against the cached inflated map and exclusions.
   * @return False for a blocked leg. Non-map missions have no map constraint.
   */
  bool PathWithinMap(const NavPath& path);

  /// Restore prior work for reporting only, never for navigation.
  F2CPath PriorWork() const {
    return checkpoint_ ? checkpoint_->LoadPriorWork() : F2CPath{};
  }
  /// True while waiting for a blocked segment to become traversable.
  bool WaitingForClearance() const { return blocked_; }
  /// Advisory route positions from the latest blocked primary path check.
  const std::vector<std::size_t>& AffectedWorkCandidates() const {
    return affected_work_;
  }
  /// Successful work-segment length in metres, excluding approach and transit.
  double CompletedWorkDistance() const { return completed_work_distance_; }
  /**
   * @brief Return the current domain error code.
   */
  proto::ErrorCode Error() const { return error_; }
  const std::string& ErrorMessage() const { return message_; }
  const ComputeAction::Result& Plan() const { return plan_; }

 private:
  /** @brief Send and observe one bounded path under the retained motion gate.
   */
  BT::NodeStatus Follow(const Segment&);
  /**
   * @brief Poll one costmap request before dispatch or during motion.
   * @param[in] segment Bounded path currently selected by Follow().
   * @return SUCCESS only for a clear unsent segment. Active motion remains
   *         RUNNING until the controller finishes or a stop fails.
   */
  BT::NodeStatus ValidateSegment(const Segment& segment);
  /// Plan a tool-off route to the transfer endpoint within the original map.
  bool PrepareDetour(const Segment& segment);

  /// Route changes are applied only on the navigator thread after validation.
  enum class TransferPurpose {
    kApproach,
    kTransit,
    kDefer,
    kSuffix,
    kReturn
  };

  /** @brief Start one planner request without waiting for the remote action.
   * @param[in] target Destination in the coverage frame.
   * @param[in] purpose Route transition to apply on success.
   * @return False if the planner or required map is unavailable.
   */
  bool StartTransfer(const automsgs::msgs::geometry_msgs::PoseStamped& target,
                     TransferPurpose purpose);

  /// Probe one adjacent candidate within the shared lookahead deadline.
  bool ProbeNextWork();
  /// Request a transfer past confirmed work without committing the queue.
  bool StartDeferral(std::size_t count);
  /// Resolve an advisory lookahead without changing the completion cursor.
  BT::NodeStatus PollWorkLookahead();
  navigation::NavigationClient::PathValidationFuture lookahead_;
  std::chrono::steady_clock::time_point lookahead_deadline_{};
  std::size_t lookahead_index_{0};
  /// Confirmed contiguous work chunks, including the original blocked chunk.
  std::size_t pending_deferrals_{0};

  /// Poll once, discarding expired or superseded plans before changing the route.
  BT::NodeStatus PollTransfer();

  struct TransferResult {
    std::vector<Segment> parts;
    std::string error;
    bool success{false};
  };
  std::future<TransferResult> transfer_;
  std::shared_ptr<std::atomic<bool>> canceled_{
      std::make_shared<std::atomic<bool>>(false)};
  std::chrono::steady_clock::time_point transfer_deadline_{};
  TransferPurpose transfer_purpose_{TransferPurpose::kApproach};
  size_t transfer_index_{0};
  std::optional<Segment> pending_suffix_;

  /// Resolve the successful segment count to the next original route entry.
  /// During the first pass, all deferred IDs precede the current original ID.
  /// The final pass visits these IDs once, in their original order.
  size_t CurrentIndex() const {
    if (resuming_deferred_) return deferred_.front();
    const size_t primary_count = segments_.size() - deferred_.size();
    return index_ < primary_count ? index_ + deferred_.size()
                                  : deferred_.at(index_ - primary_count);
  }
  const Segment& CurrentSegment() const {
    return segments_[CurrentIndex()];
  }
  /// Probe the oldest deferred chunk only at a completed primary boundary.
  void ProbeDeferredWork();
  /// A clear probe permits a tool-off return, never direct motion dispatch.
  BT::NodeStatus PollDeferredWork();
  /// Retain the queued chunk and return to the unchanged primary cursor.
  void ResumePrimaryRoute();
  navigation::NavigationClient::PathValidationFuture deferred_check_;
  std::chrono::steady_clock::time_point deferred_deadline_{};
  bool resuming_deferred_{false};
  std::vector<size_t> deferred_;
  bool repositioning_{false};
  bool need_return_{false};
  navigation::NavigationClient::PathValidationFuture validation_;
  std::chrono::steady_clock::time_point validation_started_{};
  std::chrono::steady_clock::time_point retry_at_{};
  bool blocked_{false};
  /// A temporary approach never changes the manifest or completion cursor.
  std::optional<Segment> work_prefix_;
  /// Pending independent work after a persistent obstacle.
  std::optional<Segment> work_suffix_;
  /// Cancel an unsent or drained suffix attempt without crediting its gap.
  void AbandonSuffix();
  /// Suffix and deferred observations cannot trim the primary checkpoint.
  bool nonprefix_dispatch_{false};
  WorkObstruction obstruction_;
  std::optional<WorkSpatialIndex> work_index_;
  std::vector<std::size_t> affected_work_;
  /// Back off repeated failed checks until physical progress resumes.
  void ScheduleBlockedRetry();
  int retry_seconds_{1};
  bool stopping_for_obstacle_{false};
  size_t dispatch_trace_start_{0};
  uint32_t dispatch_breaks_{0};
  std::chrono::steady_clock::time_point next_monitor_{};
  std::chrono::steady_clock::time_point stop_deadline_{};
  std::optional<MapConnector> map_;
  std::vector<Segment> detour_;
  size_t detour_index_{0};
  /**
   * @brief Cancel execution and retain a diagnostic task failure.
   */
  BT::NodeStatus Fail(proto::ErrorCode, const std::string&);
  Configuration config_;
  std::shared_ptr<CoverageServer> planner_;
  navigation::NavigationClient::Ptr navigation_;
  NavigateAction::Goal goal_;
  std::shared_ptr<common::MotionDispatchGate> gate_;
  Tool tool_;
  ComputeAction::Result plan_;
  std::vector<Segment> segments_;
  size_t index_{0};
  size_t primary_completed_{0};
  bool recovering_{false};

  /// Start at most one recovery pass, without changing the saved route cursor.
  BT::NodeStatus FinishPass();
  /// Lazily construct the same inflated map for transfers and gap filtering.
  const MapConnector& ExecutionMap();
  std::function<void(const ComputeAction::Result&)> plan_ready_;
  bool computed_{false}, sent_{false}, approach_planned_{false},
      approached_{false};
  std::vector<Segment> approach_;
  size_t approach_index_{0};
  navigation::ActionSession<automsgs::actions::FollowPathAction> motion_;
  proto::ErrorCode error_{proto::NONE};
  std::string message_;
  std::optional<CoverageCheckpoint> checkpoint_;
  WorkTrace trace_;
  size_t saved_states_{0};
  double snapshot_distance_{0.0};
  /// Only the original cursor and a single uninterrupted dispatch can trim.
  bool CanRestorePrefix() const;
  double total_length_{0.0};
  double remaining_length_{0.0};
  double completed_work_distance_{0.0};
};
}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_NATIVE_EXECUTION_HPP_
