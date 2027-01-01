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
 * @file planning_trace.hpp
 * @brief Optional coverage planning diagnostics.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_PLANNING_TRACE_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_PLANNING_TRACE_HPP_

#include <cstdarg>
#include <cstdio>
#include <cstdlib>

namespace autonomy::task::coverage {

/// Check before computing expensive geometry used only for diagnostics.
inline bool PlanningTraceEnabled() {
  static const bool enabled = [] {
    const char* value = std::getenv("AUTONOMY_COVERAGE_TRACE");
    return value != nullptr && *value != '\0' && *value != '0';
  }();
  return enabled;
}

/**
 * @brief Emit a planner trace line when AUTONOMY_COVERAGE_TRACE is enabled.
 *
 * A map-level plan can add hundreds of "routed link" lines, which drowns the
 * node log during a normal run. The trace stays available for debugging by
 * exporting AUTONOMY_COVERAGE_TRACE=1.
 * @param[in] format printf style format string.
 */
inline void TracePlan(const char* format, ...) {
  if (!PlanningTraceEnabled()) {
    return;
  }
  va_list arguments;
  va_start(arguments, format);
  std::vfprintf(stderr, format, arguments);
  va_end(arguments);
}

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_PLANNING_TRACE_HPP_
