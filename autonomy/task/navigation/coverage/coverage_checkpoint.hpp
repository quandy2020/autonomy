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
 * @file coverage_checkpoint.hpp
 * @brief Persistent cursor for a single coverage task on a trusted local disk.
 */
#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_CHECKPOINT_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_CHECKPOINT_HPP_

#include <cstddef>
#include <filesystem>
#include <future>
#include <vector>

#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

/**
 * @brief Bind successful transport segments to an exact request and route.
 *
 * A fresh task owns a new directory. Observations are stored by segment
 * before the cursor advances. The scheduler must serialize executions of the same task.
 */
class CoverageCheckpoint {
 public:
  /**
   * @brief Create a new checkpoint or validate an explicit resume.
   * @param[in] config Trusted storage root and segmentation settings.
   * @param[in] goal Navigation request including task and client identity.
   * @param[in] plan Freshly computed route, never loaded as executable input.
   * @param[in] segment_count Number of transport segments after splitting.
   * @return Index of the first unconfirmed segment, possibly the end.
   * @throws RequestException For invalid identifiers or mismatched plans.
   * @throws std::exception On storage or serialization failure.
   */
  size_t Open(const Configuration& config, const NavigateAction::Goal& goal,
              const ComputeAction::Result& plan, size_t segment_count);

  /**
   * @brief Atomically commit the next successfully completed segment.
   * @param[in] completed_count Number of confirmed segments including this one.
   * @param[in] trace Current invocation observations when tracking is active.
   * @param[in] first_state First state not yet saved in a previous chunk.
   * @param[in] deferred Original indices moved to the final pass, in order.
   * @param[in] resumed_front Confirm completion of the oldest deferred chunk
   * before the final pass.
   * @throws std::exception If the cursor skips work or cannot be replaced.
   */
  void Commit(size_t completed_count, const F2CPath* trace = nullptr,
              size_t first_state = 0, const std::vector<size_t>& deferred = {},
              bool resumed_front = false);

  /// Original indices moved behind the primary pass at the last commit.
  const std::vector<size_t>& Deferred() const { return deferred_; }

  /**
   * @brief Save observations without advancing the primary route cursor.
   * @param[in] trace Append-only invocation path. Only its last state may grow.
   * @param[in] first_state Start of observations outside committed chunks.
   * @param[in] continuous True only for one uninterrupted original dispatch.
   * @param[in] flush Wait for durable completion at a stop or recovery boundary.
   */
  void Snapshot(const F2CPath& trace, size_t first_state, bool continuous,
                bool flush);

  /// Replayable observations grouped by dispatch, never executable paths.
  std::vector<F2CPath> RestoredPrefixes() const;

  /// Read committed observations plus the pending snapshot present at Open().
  F2CPath LoadPriorWork() const;

 private:
  void WriteCursor(size_t count, size_t total,
                   const std::vector<size_t>& deferred) const;
  bool allow_deferral_{false};
  std::vector<size_t> deferred_;

  std::filesystem::path directory_;
  size_t completed_{0};
  size_t restored_count_{0};
  bool track_work_{false};
  size_t segment_count_{0};
  proto::WorkObservationChunk restored_pending_;
  /// Number of immutable states referenced by the last published snapshot.
  size_t frozen_states_{0};
  std::future<size_t> pending_write_;
};

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_CHECKPOINT_HPP_
