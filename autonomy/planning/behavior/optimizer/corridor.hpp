/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file corridor.hpp
 * @brief Fit C2 quintic Bezier reference curves inside swept time-indexed
 *        spatial tubes with continuous curvature certification.
 */

#pragma once

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::CorridorSmoother
 * @brief Minimize integrated squared jerk (C2 quintic Bezier) inside certified
 *        spatio-temporal corridors while preserving shared trunk controls.
 */
class CorridorSmoother final
{
public:
    /**
     * @brief Fit C2 quintic Bezier segments for all branches; clear all
     *        references if any branch fails tube or curvature certification.
     * @param[in,out] tree Feasible decision tree updated in place.
     * @param[in] options Resolved motion limits and @c corridor_radius.
     * @param[in] scenes Root-conditioned dynamic obstacle scenarios.
     * @param[in] map Optional static swept-disc occupancy predicate.
     */
    static void Fit(Decision& tree, const Options& options,
                    const std::vector<Scenario>& scenes, const MapCheck& map);

private:
    CorridorSmoother() = delete;
    static bool Solve(Branch& branch, const Options& options, int fixed,
                      const std::vector<double>* trunk_ax,
                      const std::vector<double>* trunk_ay,
                      std::vector<double>* out_ax, std::vector<double>* out_ay);
    static bool FitBranch(Branch& branch, const Options& options,
                          const Scenario& scene, const MapCheck& map, int fixed,
                          const std::vector<double>* trunk_ax,
                          const std::vector<double>* trunk_ay,
                          std::vector<double>* out_ax,
                          std::vector<double>* out_ay);
};

}  // namespace autonomy::planning::behavior::detail
