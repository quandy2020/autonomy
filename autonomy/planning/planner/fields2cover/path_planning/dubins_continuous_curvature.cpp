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
 * @file dubins_continuous_curvature.cpp
 * @brief Continuous-curvature Dubins turns.
 *
 * Ported from Fields2Cover (BSD-3, Wageningen University).
 */

#include <cmath>
#include <vector>

#include "autonomy/common/math/steering/clothoid/dubins.hpp"
#include "autonomy/common/math/steering/clothoid/dubins_zero_zero.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/dubins_continuous_curvature.hpp"
#include "autonomy/planning/planner/fields2cover/path_planning/steering_path.hpp"

namespace autonomy::planning::planner::fields2cover::pp {

namespace {

/**
 * @brief Estimate loops from signed and absolute winding in revolutions.
 * @param[in] controls Steering primitives in travel order.
 * @return True for excessive winding in one arc or across the turn.
 * @note Loop heuristic contributed by Phact (https://phact.nl/).
 */
bool HasLoop(const std::vector<steer::Control>& controls) {
    double net_turns = 0.0;
    double absolute_turns = 0.0;
    for (const auto& control : controls) {
        const double turns = 0.5 * control.delta_s * control.kappa / M_PI;
        if (std::abs(turns) > 0.9)
            return true;
        net_turns += turns;
        absolute_turns += std::abs(turns);
    }
    return std::abs(net_turns) > 0.9 || absolute_turns > 1.5;
}

/** @brief Relax curvature limits on loops and integrate the final candidate
 * once. */
template <typename StateSpace>
F2CPath PlanDubinsTurn(const F2CRobot& robot, double step,
                       const steer::State& start, const steer::State& end,
                       bool fix_loops) {
    constexpr int kMaxRetries = 21;
    for (int retry = 0;; ++retry) {
        StateSpace state_space(robot.GetMaxCurv() / (1.0 + 0.05 * retry),
                               robot.GetMaxDiffCurv() / (1.0 + 0.2 * retry),
                               step, true);
        const auto controls = state_space.GetControls(start, end);
        if (!fix_loops || retry == kMaxRetries || !HasLoop(controls)) {
            return SteerStatesToPath(state_space.Integrate(start, controls),
                                     robot.GetTurnVel());
        }
    }
}

}  // namespace

F2CPath DubinsCurvesCC::CreateSimpleTurn(const F2CRobot& robot,
                                         double endpoint_distance,
                                         double start_angle, double end_angle) {
    return PlanDubinsTurn<steer::Cc00DubinsStateSpace>(
        robot, discretization_, {0.0, 0.0, start_angle, 0.0, 0.0},
        {endpoint_distance, 0.0, end_angle, 0.0, 0.0}, /*fix_loops=*/true);
}

F2CPath DubinsCurvesCC::CreateConstrainedTurn(
    const F2CRobot& robot, const F2CPoint& start_point, double start_angle,
    double start_curvature, const F2CPoint& end_point, double end_angle,
    double end_curvature, bool fix_loops) {
    return PlanDubinsTurn<steer::CcDubinsStateSpace>(
        robot, discretization_,
        {start_point.GetX(), start_point.GetY(), start_angle, start_curvature,
         0.0},
        {end_point.GetX(), end_point.GetY(), end_angle, end_curvature, 0.0},
        fix_loops);
}

bool DubinsCurvesCC::HasContinuousCurvature() const {
    return true;
}

}  // namespace autonomy::planning::planner::fields2cover::pp
