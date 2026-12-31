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
 * @file work_trace.hpp
 * @brief Observed motion while the cleaning tool is acknowledged and active.
 */
#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_TRACE_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_TRACE_HPP_

#include <cstdint>
#include <optional>

#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

/**
 * @brief Accumulate independent measured work intervals for one invocation.
 *
 * A segment change, stale transform or pose jump breaks the trace. No
 * interpolation is made from a planned endpoint or across a tool-off period.
 */
class WorkTrace {
 public:
  /** @brief Initialize live area tracking before the first work sample. */
  void InitializeGrid(const F2CCells& target, double tool_width) {
    grid_.emplace(target, tool_width);
  }

  /// Live coverage from raw observations, or nullptr when tracking is disabled.
  const f2c::CoverageGrid* Grid() const { return grid_ ? &*grid_ : nullptr; }

  /**
   * @brief Reject transforms acquired before confirmed work began.
   * @param[in] start_ns Earliest admissible timestamp in the transform clock.
   */
  void BeginInterval(int64_t start_ns) {
    EndInterval();
    interval_start_ns_ = start_ns;
    missing_ = false;
  }

  /** @brief End a work interval without inventing a final pose. */
  void EndInterval() {
    previous_.reset();
    can_extend_ = false;
  }

  /** @brief Mark a missing observation and prevent bridging across the gap. */
  void MissingPose();

  /**
   * @brief Observe a fresh localization sample while the tool is active.
   * @param[in] pose Robot centre in the planning frame, in metres.
   * @param[in] time_ns Transform timestamp in nanoseconds.
   * @param[in] speed_limit Configured travel speed in metres per second.
   */
  void Observe(const F2CPoint& pose, int64_t time_ns, double speed_limit);

  /// Measured travel in metres, including repeated passes.
  double Distance() const { return distance_; }
  /// Number of interruptions due to missing or implausible localization.
  uint32_t Breaks() const { return breaks_; }
  /// Work-only geometry, excluding motion without a valid sample pair.
  const F2CPath& Path() const { return path_; }

 private:
  std::optional<F2CPoint> previous_;
  int64_t interval_start_ns_{0};
  int64_t previous_ns_{0};
  std::optional<f2c::CoverageGrid> grid_;
  F2CPath path_;
  bool can_extend_{false};
  double distance_{0.0};
  uint32_t breaks_{0};
  bool missing_{false};
};

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_TRACE_HPP_
