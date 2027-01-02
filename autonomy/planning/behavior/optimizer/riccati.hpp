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
 * @file riccati.hpp
 * @brief Local feedback Riccati recursion for a multi-level contingency
 *        trajectory tree (MARC tree-iLQR backward pass).
 */

#pragma once

#include <Eigen/Core>

#include "autonomy/planning/behavior/policy/topology.hpp"
#include "autonomy/planning/behavior/prediction.hpp"

namespace autonomy::planning::behavior::detail {

/** @brief Affine feedback gain on (x, y, yaw, speed) plus feedforward column. */
using Gain = Eigen::Matrix<double, 2, 5>;

/** @brief Reusable scratch buffers for zero-allocation tree-iLQR iterations. */
struct RiccatiWorkspace {
    using Value = Eigen::Matrix<double, 4, 5>;
    std::vector<double> weights;
    std::vector<Value> children;
    std::vector<Value> nodes;
    std::vector<double> mass;
};

/**
 * @class autonomy::planning::behavior::detail::RiccatiSolver
 * @brief Solve the regularized tree-iLQR backward recursion with exact
 *        fixed-control propagation on braking segments.
 */
class RiccatiSolver final
{
public:
    /**
     * @brief Solve each branch suffix backwards and merge values at shared
     *        tree nodes using caller-owned scratch buffers.
     * @param[in] topology Scenario-tree nonanticipativity ownership map.
     * @param[in] tree Current feasible contingency trajectory tree.
     * @param[in] goal Local navigation target in the planning frame (m).
     * @param[in] o Resolved motion limits and CVaR parameters.
     * @param[in] scenes Root-conditioned dynamic obstacle scenarios.
     * @param[in] damping Positive Levenberg-Marquardt control regularization.
     * @param[out] gains Output gain buffer resized to @c branches * steps.
     * @param[in] clearance Optional static distance/gradient query for
     *                      repulsive wall potential in the backward pass.
     * @param[in,out] workspace Optional reusable scratchpad to avoid per-step
     *                          heap allocations.
     */
    static void Backward(const TreeTopology& topology, const Decision& tree,
                         const Point& goal, const Options& o,
                         const std::vector<Scenario>& scenes, double damping,
                         std::vector<Gain>& gains,
                         const ClearanceCheck& clearance = {},
                         RiccatiWorkspace* workspace = nullptr);

    /**
     * @brief Convenience overload returning newly allocated gains with default
     *        damping (0.1).
     * @param[in] topology Scenario-tree nonanticipativity ownership map.
     * @param[in] tree Current feasible contingency trajectory tree.
     * @param[in] goal Local navigation target in the planning frame (m).
     * @param[in] o Resolved motion limits and CVaR parameters.
     * @param[in] scenes Root-conditioned dynamic obstacle scenarios.
     * @param[in] clearance Optional static distance/gradient query.
     * @return Feedback gains indexed by @c step * branches + branch.
     */
    static std::vector<Gain> Backward(const TreeTopology& topology,
                                      const Decision& tree, const Point& goal,
                                      const Options& o,
                                      const std::vector<Scenario>& scenes,
                                      const ClearanceCheck& clearance = {});

private:
    RiccatiSolver() = delete;
    using Value = Eigen::Matrix<double, 4, 5>;
    static void AddPosition(Value& v, double x, double y, double weight);
    static void AddObstacle(Value& v, const Point& p, int step,
                            const Scenario& scene, const Options& o,
                            double weight);
    static void AddStaticObstacle(Value& v, const Point& p, const Options& o,
                                  const ClearanceCheck& clearance,
                                  double weight);
    static Gain Eliminate(const State& a, const State& b, const Options& o,
                          double damping, bool fixed_brake, Value& value);
};

}  // namespace autonomy::planning::behavior::detail
