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
 * @file dubins_continuous_curvature.hpp
 * @brief Continuous-curvature Dubins turns.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include "autonomy/planning/planner/fields2cover/path_planning/turning_base.hpp"
#include "autonomy/planning/planner/fields2cover/types.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

/**
 * @brief Dubins' curves planner with continuous curves.
 */
class DubinsCurvesCC : public TurningBase
{
public:
    /**
     * @brief Plan a continuous-curvature Dubins turn.
     * @param[in] robot Robot kinematic limits.
     * @param[in] endpoint_distance Distance between start and end points.
     * @param[in] start_angle Incoming heading.
     * @param[in] end_angle Outgoing heading.
     * @return Discretized turn path.
     */
    F2CPath CreateSimpleTurn(const F2CRobot& robot, double endpoint_distance,
                             double start_angle, double end_angle) override;

    /**
     * @brief Whether this planner produces C1-continuous turns.
     * @return Always true.
     */
    bool HasContinuousCurvature() const override;

    /**
     * @brief Plan a CC-Dubins turn with curvature constraints at both ends.
     * @param[in] robot Robot kinematic limits.
     * @param[in] start_point Start point.
     * @param[in] start_angle Incoming heading.
     * @param[in] start_curvature Curvature at the start.
     * @param[in] end_point End point.
     * @param[in] end_angle Outgoing heading.
     * @param[in] end_curvature Curvature at the end.
     * @param[in] fix_loops Retry looping turns with relaxed limits, up to 21
     * times.
     * @return Discretized turn path.
     */
    F2CPath CreateConstrainedTurn(const F2CRobot& robot,
                                  const F2CPoint& start_point,
                                  double start_angle, double start_curvature,
                                  const F2CPoint& end_point, double end_angle,
                                  double end_curvature, bool fix_loops = false);
};

}  // namespace autonomy::planning::planner::fields2cover::pp
