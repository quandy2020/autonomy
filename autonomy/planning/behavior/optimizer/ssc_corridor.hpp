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
 * @file ssc_corridor.hpp
 * @brief EPSILON-aligned 3D spatio-temporal semantic corridor (SSC) cube
 *        construction and anisotropic inflation for planar mobile robots.
 */

#pragma once

#include <vector>

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::SscCorridor
 * @brief Build and anisotropically inflate per-segment spatio-temporal safety
 *        cubes [x_lb, x_ub] x [y_lb, y_ub] x [t_lb, t_ub] around a discrete
 *        seed trajectory, adapted from HKUST EPSILON SscMap.
 */
class SscCorridor final
{
public:
    /**
     * @brief Construct certified spatio-temporal cubes for one contingency
     *        branch.
     *
     * Each segment starts from an initial seed cube spanning consecutive
     * trajectory states padded by @c corridor_radius, then optionally inflates
     * independently along (+x, -x, +y, -y) up to @c ssc_max_inflate while
     * checking both static map occupancy and dynamic moving-disc sweeps.
     * @param[in] branch Contingency branch carrying the discrete seed path.
     * @param[in] options Resolved motion limits, @c corridor_radius, and
     *                    @c ssc_max_inflate.
     * @param[in] scene Dynamic obstacle scenario for this branch.
     * @param[in] map Optional static swept-disc occupancy predicate.
     * @param[out] cubes Output certified spatio-temporal cubes (size == steps).
     * @return True when every segment has a certified collision-free cube.
     */
    static bool Build(const Branch& branch, const Options& options,
                      const Scenario& scene, const MapCheck& map,
                      std::vector<SpatioTemporalCube>& cubes);

private:
    SscCorridor() = delete;

    static bool IsCubeFree(const SpatioTemporalCube& cube, int step,
                           const Options& options, const Scenario& scene,
                           const MapCheck& map);

    static void InflateCube(SpatioTemporalCube& cube, int step,
                            const Options& options, const Scenario& scene,
                            const MapCheck& map);
};

}  // namespace autonomy::planning::behavior::detail
