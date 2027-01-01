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
 * @file dubins_curves.cpp
 * @brief Forward-only Dubins turns.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include "autonomy/planning/planner/fields2cover/path_planning/dubins_curves.hpp"
#include "autonomy/common/math/steering/dubins.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/steering_path.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

F2CPath DubinsCurves::CreateSimpleTurn(const F2CRobot& robot,
                                       double endpoint_distance,
                                       double start_angle, double end_angle) {
    steer::DubinsStateSpace state_space(robot.GetMaxCurv(), discretization_,
                                        true);
    return SteerStatesToPath(
        state_space.GetPath({0.0, 0.0, start_angle, 0.0, 0.0},
                            {endpoint_distance, 0.0, end_angle, 0.0, 0.0}),
        robot.GetTurnVel());
}

}  // namespace autonomy::planning::planner::fields2cover::pp
