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
 * @file differential_drive_turn.hpp
 * @brief Differential-drive (in-place spin + straight transit) turn planner.
 */

#include "autonomy/planning/planner/fields2cover/path_planning/turning_base.hpp"
#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

/**
 * @class autonomy::planning::planner::fields2cover::pp::DiffDriveTurn
 * @brief Zero-radius turn planner suited for differential-drive cleaning
 * robots.
 */
class DiffDriveTurn : public TurningBase
{
public:
    /**
     * @brief Plan an in-place spin, straight transit, and final in-place spin.
     * @param[in] robot Robot speed limits.
     * @param[in] endpoint_distance Distance between start and end points.
     * @param[in] start_angle Incoming heading.
     * @param[in] end_angle Outgoing heading.
     * @return Discretized differential-drive connection path.
     */
    F2CPath CreateSimpleTurn(const F2CRobot& robot, double endpoint_distance,
                             double start_angle, double end_angle) override;

    /**
     * @brief Whether this planner supports zero-radius in-place rotation.
     * @return Always true.
     */
    bool AllowsInPlaceTurn() const override;

    /**
     * @brief Set maximum heading increment between consecutive SPIN states
     * [rad].
     */
    void SetAngleStep(double step_rad);

    /**
     * @brief Get maximum heading increment between consecutive SPIN states
     * [rad].
     */
    double GetAngleStep() const;

private:
    double angle_step_{0.1};  // [rad]
};

}  // namespace autonomy::planning::planner::fields2cover::pp
