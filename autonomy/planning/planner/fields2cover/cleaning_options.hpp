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

#pragma once

/**
 * @file cleaning_options.hpp
 * @brief Configure tool operation, recovery and motion limits.
 */

#include <optional>

#include "autonomy/planning/planner/fields2cover/fields2cover.hpp"

namespace autonomy::planning::planner::fields2cover {

/**
 * @brief Configuration for a cleaning-robot mission built on top of
 * Fields2Cover.
 */
struct CleaningOptions {
    Options planner_options{};

    bool enable_edge_clean{true};
    double edge_step_size{0.1};  // [m]

    std::optional<F2CPoint> dock_point;
    double dock_heading{0.0};
    bool return_to_dock{true};

    F2CCells no_go_zones;
    F2CCells mop_free_zones;
    bool is_mopping{false};

    bool apply_velocity_profile{true};
    double max_accel{0.5};    // [m/s^2]
    double max_decel{0.5};    // [m/s^2]
    double turn_speed{0.25};  // [m/s]

    /// Compute the planned footprint after routing. Polygon operations are
    /// opt-in.
    bool evaluate_coverage{false};
    /// Try one additional pass over uncovered components before returning home.
    bool enable_supplemental_pass{false};
    /// Ignore smaller components during recovery only, in square metres.
    double min_gap_area{0.01};

    /// Angular speed limit for moving segments [rad/s]. Zero disables it.
    double max_angular_speed{0.0};
    /// Lateral acceleration limit [m/s^2]. Zero disables it.
    double max_lateral_accel{0.0};
};

}  // namespace autonomy::planning::planner::fields2cover
