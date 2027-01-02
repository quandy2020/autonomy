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
 * @file scene.hpp
 * @brief Scene preparation, reachability pruning, and planar swept-disc tests.
 */

#pragma once

#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/**
 * @class autonomy::planning::behavior::detail::Scene
 * @brief Validate, prune, and query constant-velocity moving-disc predictions.
 */
class Scene final
{
public:
    /** @brief Range beyond the inflated footprint that incurs proximity cost. */
    static constexpr double kProximity = 0.5;

    /**
     * @brief Validate a planar automsgs Agent before reachability pruning.
     * @param[in] agent Observed dynamic obstacle message.
     * @return True when position, linear velocity, and radius are finite and
     *         non-negative.
     */
    static bool ValidAgent(const Obstacle& agent);

    /**
     * @brief Test whether an obstacle can enter the robot's proximity envelope
     *        within the planning horizon.
     * @param[in] robot Current robot position in the planning frame.
     * @param[in] agent Validated moving-disc obstacle.
     * @param[in] options Resolved motion limits and horizon length.
     * @return True if @p agent can come within kProximity of the robot.
     */
    static bool Reachable(const Point& robot, const Obstacle& agent,
                          const Options& options);

    /**
     * @brief Compute planar Euclidean distance between two points.
     * @param[in] a First point (m).
     * @param[in] b Second point (m).
     * @return Distance in metres.
     */
    static double Distance(const Point& a, const Point& b);

    /**
     * @brief Check that both planar coordinates (x, y) are finite.
     * @param[in] p Point to inspect.
     * @return True when both x and y are finite.
     */
    static bool Finite(const Point& p);

    /**
     * @brief Validate scenarios, normalize weights, and discard unreachable
     *        obstacles.
     * @param[in] request Current planning request.
     * @param[in] options Resolved planning options.
     * @param[out] scenes Output normalized and pruned scenario vector.
     * @return True when all scenarios and agents are valid.
     */
    static bool Prepare(const Request& request, const Options& options,
                        std::vector<Scenario>& scenes);

    /**
     * @brief Compute the minimum signed clearance over one linear swept step.
     * @param[in] a Robot segment start position (m).
     * @param[in] b Robot segment end position (m).
     * @param[in] d Constant-velocity obstacle.
     * @param[in] time Obstacle progress start time (s).
     * @param[in] duration Obstacle motion duration during the step (s).
     * @param[in] o Resolved motion and clearance options.
     * @return Signed clearance in metres (<= 0 indicates swept contact).
     */
    static double SweptGap(const Point& a, const Point& b, const Obstacle& d,
                           double time, double duration, const Options& o);

    /**
     * @brief Evaluate nominal constant-velocity clearance at discrete @p step.
     * @param[in] a Robot segment start position (m).
     * @param[in] b Robot segment end position (m).
     * @param[in] obstacle Moving-disc obstacle.
     * @param[in] step Zero-based planning step index.
     * @param[in] options Resolved motion and clearance options.
     * @return Signed clearance in metres.
     */
    static double Clearance(const Point& a, const Point& b,
                            const Obstacle& obstacle, int step,
                            const Options& options);

    /**
     * @brief Test static map clearance for a single-circle or multi-circle
     *        footprint along the transition from @p a to @p b.
     * @param[in] a Start-of-step robot state.
     * @param[in] b End-of-step robot state.
     * @param[in] options Resolved options carrying @c footprint_offsets.
     * @param[in] is_free Optional static swept-disc occupancy predicate.
     * @return True when @p is_free is empty or every footprint disc is free.
     */
    static bool FootprintFree(const State& a, const State& b,
                              const Options& options, const MapCheck& is_free);

    /**
     * @brief Compute minimum dynamic obstacle clearance over all footprint
     *        discs (single disc at 0 when @c footprint_offsets is empty).
     * @param[in] a Start-of-step robot state.
     * @param[in] b End-of-step robot state.
     * @param[in] obstacle Moving-disc obstacle.
     * @param[in] step Zero-based planning step index.
     * @param[in] options Resolved options carrying @c footprint_offsets.
     * @return Minimum signed clearance in metres across all footprint discs.
     */
    static double FootprintClearance(const State& a, const State& b,
                                     const Obstacle& obstacle, int step,
                                     const Options& options);

private:
    Scene() = delete;
};

}  // namespace autonomy::planning::behavior::detail
