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
 * @file work_obstruction.hpp
 * @brief Confirmation and retry policy for blocked coverage passes.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_OBSTRUCTION_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_OBSTRUCTION_HPP_

#include <automsgs/srvs/is_path_valid.pb.h>

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <optional>
#include <vector>

namespace autonomy::task::coverage {

/**
 * @brief Tracks repeated strict checks of the same unsent work geometry.
 *
 * A validation reply is evidence for bypass selection only. It never grants
 * permission to dispatch motion or replaces the next live costmap query.
 */
class WorkObstruction {
 public:
  using Clock = std::chrono::steady_clock;
  using Reply = automsgs::srvs::IsPathValid_Response;
  enum class Decision { kConfirm, kTryBypass, kCoolingDown };

  /**
   * @brief Validates the planner's ascending list of blocked pose indices.
   * @param[in] reply Strict path check for an unsent or active segment.
   * @param[in] pose_count Number of poses in the exact path sent for
   * validation.
   * @return False for missing evidence, contradictory status or invalid
   * indices.
   */
  static bool IsConsistent(const Reply& reply, int pose_count) {
    if (!reply.strict_validation_performed() || pose_count <= 0 ||
        reply.is_valid() != (reply.invalid_pose_indices_size() == 0)) {
      return false;
    }
    int previous = -1;
    for (const int index : reply.invalid_pose_indices()) {
      if (index <= previous || index >= pose_count) return false;
      previous = index;
    }
    return true;
  }

  /**
   * @brief Confirms only identical blocked samples on an unchanged segment.
   * @param[in] segment Original route index, including deferred work.
   * @param[in] reply Consistent blocked reply from a full, unsent path check.
   * @param[in] now Monotonic arrival time of this observation.
   * @return Whether to wait, plan a bypass, or use ordinary deferral.
   */
  Decision Observe(std::size_t segment, const Reply& reply,
                   Clock::time_point now) {
    const auto& indices = reply.invalid_pose_indices();
    if (segment_ != segment || !std::equal(indices.begin(), indices.end(),
                                           blocked_.begin(), blocked_.end())) {
      segment_ = segment;
      blocked_.assign(indices.begin(), indices.end());
      retry_after_ = Clock::time_point{};
      return Decision::kConfirm;
    }
    return now < retry_after_ ? Decision::kCoolingDown : Decision::kTryBypass;
  }

  /// Allow two maximum backoff periods before retrying the same bypass.
  void Failed(Clock::time_point now) {
    retry_after_ = now + std::chrono::seconds(8);
  }

  /// Discard evidence on clearance, trimming or replacement of the route.
  void Clear() {
    segment_.reset();
    blocked_.clear();
    retry_after_ = Clock::time_point{};
  }

 private:
  std::optional<std::size_t> segment_;
  std::vector<int> blocked_;
  Clock::time_point retry_after_{};
};

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_WORK_OBSTRUCTION_HPP_
