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

#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

/**
 * @brief Bind successful transport segments to an exact request and route.
 *
 * A fresh task owns a new directory. Only the small cursor is replaced after
 * each success. The scheduler must serialize executions of the same task.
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
   * @throws std::exception If the cursor skips work or cannot be replaced.
   */
  void Commit(size_t completed_count);

 private:
  void WriteCursor(size_t count) const;

  std::filesystem::path directory_;
  size_t completed_{0};
  size_t segment_count_{0};
};

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_CHECKPOINT_HPP_
