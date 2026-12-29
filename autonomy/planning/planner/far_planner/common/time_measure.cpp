/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file time_measure.cpp
 * @brief Named wall-clock timers used by FAR graph and planning stages (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/time_measure.hpp"

#include "autonomy/common/logging.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

using Clock = std::chrono::high_resolution_clock;

/**
 * @brief Milliseconds elapsed since `start`.
 * @param[in] start Instant returned by Clock::now() at timer start.
 * @return Elapsed milliseconds.
 */
double ElapsedMilliseconds(const Clock::time_point& start) {
    const auto duration = std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - start);
    return static_cast<double>(duration.count()) / 1000.0;
}

}  // namespace

TimeMeasure::TimeMeasure() = default;

TimeMeasure::~TimeMeasure() = default;

std::unordered_map<std::string, std::chrono::time_point<std::chrono::high_resolution_clock>> TimeMeasure::Snapshot() const {
    return running_timers_;
}

void TimeMeasure::Restore(const std::unordered_map<std::string, std::chrono::time_point<std::chrono::high_resolution_clock>>& snapshot) {
    running_timers_ = snapshot;
}

void TimeMeasure::StartTime(const std::string& timer_name, bool is_reset) {
    const auto iterator = running_timers_.find(timer_name);
    const auto start = Clock::now();
    if (iterator == running_timers_.end()) {
        running_timers_.insert({timer_name, start});
    } else if (is_reset) {
        iterator->second = start;
    }
}

double TimeMeasure::EndTime(const std::string& timer_name, bool is_output) {
    const auto iterator = running_timers_.find(timer_name);
    if (iterator == running_timers_.end()) {
        return -1.0;
    }
    const double elapsed = ElapsedMilliseconds(iterator->second);
    if (is_output) {
        AINFO << timer_name << " Time: " << elapsed << "ms";
    }
    running_timers_.erase(iterator);
    return elapsed;
}

double TimeMeasure::RecordTime(const std::string& timer_name) {
    const auto iterator = running_timers_.find(timer_name);
    if (iterator == running_timers_.end()) {
        return -1.0;
    }
    return ElapsedMilliseconds(iterator->second);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
