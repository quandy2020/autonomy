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

#include "autonomy/task/navigation/coverage/work_trace.hpp"

#include <cmath>

namespace autonomy::task::coverage {

void WorkTrace::MissingPose() {
  if (!missing_) {
    ++breaks_;
  }
  missing_ = true;
  EndInterval();
}

void WorkTrace::Observe(const F2CPoint& pose, int64_t time_ns,
                        double speed_limit) {
  if (!std::isfinite(pose.GetX()) || !std::isfinite(pose.GetY()) ||
      !std::isfinite(speed_limit) || speed_limit <= 0.0 || time_ns <= 0) {
    MissingPose();
    return;
  }
  if (time_ns < interval_start_ns_) {
    MissingPose();
    return;
  }
  if (previous_) {
    if (time_ns == previous_ns_) {
      return;
    }
    const double elapsed = static_cast<double>(time_ns - previous_ns_) * 1e-9;
    const double distance = previous_->Distance(pose);
    // Permit small localization noise but never join a localization reset.
    constexpr double kMaxInterval = 0.5;
    constexpr double kPositionTolerance = 0.02;
    if (elapsed < 0.0 || elapsed > kMaxInterval ||
        distance > speed_limit * elapsed + kPositionTolerance) {
      MissingPose();
    } else if (distance >= 1e-6) {
      path_.AppendStraight(*previous_, pose, speed_limit,
                           f2c::types::PathSectionType::SWATH);
      distance_ += distance;
      auto& states = path_.GetStates();
      const auto& sample = states.back();
      // Rasterize the original pair exactly once, even when the stored
      // tail grows without changing the number of states.
      if (grid_) grid_->Observe(sample);
      if (can_extend_) {
        auto& tail = states[states.size() - 2];
        constexpr double kAngleTolerance = 1e-10;
        constexpr double kEndpointTolerance = 1e-8;
        const double length = tail.len + sample.len;
        if (tail.velocity == sample.velocity &&
            F2CPoint::GetAngleDiffAbs(tail.angle, sample.angle) <= kAngleTolerance &&
            tail.AtEnd().Distance(sample.point) <= kEndpointTolerance &&
            tail.point.GetPointFromAngle(tail.angle, length).Distance(pose) <=
                kEndpointTolerance) {
          tail.len = length;
          states.pop_back();
        }
      }
      can_extend_ = true;
    }
  }
  previous_ = pose;
  previous_ns_ = time_ns;
  missing_ = false;
}

}  // namespace autonomy::task::coverage
