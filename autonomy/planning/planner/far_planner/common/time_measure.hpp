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
 * @file time_measure.hpp
 * @brief Named wall-clock timers used by FAR graph and planning stages.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_TIME_MEASURE_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_TIME_MEASURE_HPP_

#include <chrono>
#include <string>
#include <unordered_map>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::TimeMeasure
 * @brief Start, query, and stop named timers; durations are reported in milliseconds.
 */
class TimeMeasure {
public:
    /**
     * @brief Construct an empty timer table.
     */
    TimeMeasure();

    /**
     * @brief Destroy the timer table.
     */
    ~TimeMeasure();

    /**
     * @brief Copy the active timer table for StaticSnapshot capture.
     * @return Snapshot of named start instants.
     */
    std::unordered_map<std::string, std::chrono::time_point<std::chrono::high_resolution_clock>> Snapshot() const;

    /**
     * @brief Restore a previously captured timer table.
     * @param[in] snapshot timer table returned by Snapshot().
     */
    void Restore(const std::unordered_map<std::string, std::chrono::time_point<std::chrono::high_resolution_clock>>& snapshot);

    /**
     * @brief Start `timer_name`; restart it if `is_reset` is true.
     * @param[in] timer_name timer identifier.
     * @param[in] is_reset True to overwrite an existing start instant.
     */
    void StartTime(const std::string& timer_name, bool is_reset = false);

    /**
     * @brief Stop `timer_name` and return elapsed milliseconds.
     * @param[in] timer_name timer identifier.
     * @param[in] is_output True to log the duration with AINFO.
     * @return Elapsed milliseconds, or -1 if the timer was not started.
     */
    double EndTime(const std::string& timer_name, bool is_output = true);

    /**
     * @brief Elapsed milliseconds since start without stopping the timer.
     * @param[in] timer_name timer identifier.
     * @return Elapsed milliseconds, or -1 if the timer was not started.
     */
    double RecordTime(const std::string& timer_name);

private:
    // Named start instants of currently running timers.
    std::unordered_map<std::string, std::chrono::time_point<std::chrono::high_resolution_clock>> running_timers_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_COMMON_TIME_MEASURE_HPP_
