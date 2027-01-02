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
 * @file riccati.cpp
 * @brief Tree iLQR backward pass for the midpoint unicycle (implementation).
 */
#include "autonomy/planning/behavior/optimizer/riccati.hpp"
#include <Eigen/Cholesky>
#include <cmath>
#include "autonomy/planning/behavior/policy/cvar.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"

namespace autonomy::planning::behavior::detail {

// Quadratic distance surrogate with bounded curvature near the goal.
void RiccatiSolver::AddPosition(Value& v, double x, double y, double weight) {
    const double scale = weight / std::max(0.05, std::hypot(x, y));
    v(0, 0) += std::abs(scale);
    v(1, 1) += std::abs(scale);
    v(0, 4) += scale * x;
    v(1, 4) += scale * y;
}

// Linearize the closest approaching disc at the next sample.
// Exact swept separation is enforced again in the forward pass.
void RiccatiSolver::AddObstacle(Value& v, const Point& p, int step,
                                const Scenario& scene, const Options& o,
                                double weight) {
    double closest = Scene::kProximity, x = 0, y = 0;
    for (const auto& agent : scene.obstacles) {
        const auto& center = agent.position().position();
        const auto& velocity = agent.velocity().linear();
        const double dx = p.x() - center.x() - step * o.dt() * velocity.x();
        const double dy = p.y() - center.y() - step * o.dt() * velocity.y();
        const double gap =
            std::hypot(dx, dy) - o.radius() - o.margin() - agent.radius();
        if (gap < closest) {
            closest = gap;
            x = dx;
            y = dy;
        }
    }
    if (closest < Scene::kProximity)
        AddPosition(v, x, y, -weight * o.dt());
}

void RiccatiSolver::AddStaticObstacle(Value& v, const Point& p,
                                      const Options& o,
                                      const ClearanceCheck& clearance,
                                      double weight) {
    if (!clearance)
        return;
    const double envelope = o.radius() + o.margin() + Scene::kProximity;
    double gx = 0.0, gy = 0.0;
    const double dist = clearance(p, envelope, gx, gy);
    if (dist < envelope && (gx * gx + gy * gy) > 1e-12) {
        const double penetration = envelope - dist;
        // Repulsive quadratic barrier pushing state along outward unit normal.
        const double gain = weight * o.dt() * (1.0 + 2.0 * penetration);
        v(0, 0) += gain * gx * gx;
        v(1, 1) += gain * gy * gy;
        v(0, 1) += gain * gx * gy;
        v(1, 0) += gain * gx * gy;
        v(0, 4) -= gain * gx;
        v(1, 4) -= gain * gy;
    }
}

// Eliminate speed and yaw increments from a regularized quadratic.
// When fixed_brake is true, the forward pass applies fixed max braking
// (du = 0), so only the state transition A propagates the value function.
Gain RiccatiSolver::Eliminate(const State& a, const State& b, const Options& o,
                              double damping, bool fixed_brake, Value& value) {
    const double dt = o.dt();
    const double angle = (a.yaw + b.yaw) * 0.5;
    const Eigen::Vector2d heading(std::cos(angle), std::sin(angle));
    const Eigen::Vector2d tangent(-heading.y(), heading.x());
    Eigen::Matrix4d A = Eigen::Matrix4d::Identity();
    A.block<2, 1>(0, 2) = 0.5 * (a.speed + b.speed) * dt * tangent;
    A.block<2, 1>(0, 3) = dt * heading;
    const Eigen::Matrix4d H = value.leftCols<4>();
    const Eigen::Vector4d g = value.col(4);
    if (fixed_brake) {
        value << A.transpose() * H * A, A.transpose() * g;
        return Gain::Zero();
    }
    Eigen::Matrix<double, 4, 2> B = Eigen::Matrix<double, 4, 2>::Zero();
    B.topRows<2>() = 0.5 * A.block<2, 2>(0, 2).rowwise().reverse();
    B(3, 0) = 1;
    B(2, 1) = 1;
    Eigen::Matrix2d control = B.transpose() * H * B;
    Gain cross;
    cross << B.transpose() * H * A, B.transpose() * g;
    const Eigen::Vector2d delta(b.speed - a.speed, b.yaw - a.yaw);
    for (int i = 0; i < 2; ++i) {
        const double curvature =
            (i == 0 ? 0.02 : 0.04) / std::max(0.01, std::abs(delta[i]));
        control(i, i) += curvature + damping;
        cross(i, 4) += curvature * delta[i];
    }
    // Soft augmented-Lagrangian box penalty near acceleration / yaw-rate bounds.
    const double dv_limit = o.acceleration() * dt;
    const double dyaw_limit = o.max_yaw_rate() * dt;
    constexpr double kBarrierRho = 2.0;
    auto add_box_barrier = [&](int idx, double val, double lim) {
        const double slack = 0.95 * lim;
        if (val > slack) {
            control(idx, idx) += kBarrierRho;
            cross(idx, 4) += kBarrierRho * (val - slack);
        } else if (val < -slack) {
            control(idx, idx) += kBarrierRho;
            cross(idx, 4) += kBarrierRho * (val + slack);
        }
    };
    add_box_barrier(0, delta[0], dv_limit);
    add_box_barrier(1, delta[1], dyaw_limit);

    const Eigen::LDLT<Eigen::Matrix2d> ldlt(control);
    value << A.transpose() * H * A, A.transpose() * g;
    if (ldlt.info() != Eigen::Success || !ldlt.isPositive())
        return Gain::Zero();
    const Gain gain = -ldlt.solve(cross);
    if (!gain.allFinite())
        return Gain::Zero();
    value += cross.leftCols<4>().transpose() * gain;
    return gain;
}

void RiccatiSolver::Backward(const TreeTopology& topology, const Decision& tree,
                             const Point& goal, const Options& o,
                             const std::vector<Scenario>& scenes,
                             double damping, std::vector<Gain>& gains,
                             const ClearanceCheck& clearance,
                             RiccatiWorkspace* workspace) {
    RiccatiWorkspace local_ws;
    RiccatiWorkspace& ws = workspace ? *workspace : local_ws;
    const int n = static_cast<int>(tree.branches.size());
    Cvar::TailWeights(tree, o.alpha(), ws.weights);
    gains.assign(n * o.steps(), Gain::Zero());
    ws.children.assign(n, Value::Zero());
    ws.nodes.resize(n);
    ws.mass.resize(n);
    for (int i = o.steps() - 1; i >= 1; --i) {
        std::fill(ws.nodes.begin(), ws.nodes.end(), Value::Zero());
        std::fill(ws.mass.begin(), ws.mass.end(), 0.);
        for (int j = 0; j < n; ++j) {
            const int k = topology.Owner(i, j);
            ws.nodes[k] += ws.children[j];
            ws.mass[k] += ws.weights[j];
            const auto& p = tree.branches[j].trajectory[i + 1].position;
            AddObstacle(ws.nodes[k], p, i + 1, scenes[j], o, ws.weights[j]);
        }
        for (int k = 0; k < n; ++k) {
            if (ws.mass[k] <= 0)
                continue;
            // Divide by node mass before eliminating the common control so the
            // regularization and effort terms have the same units at every
            // depth.
            ws.nodes[k] /= ws.mass[k];
            const auto& branch = tree.branches[k];
            const auto& path = branch.trajectory;
            const auto& p = path[i + 1].position;
            AddStaticObstacle(ws.nodes[k], p, o, clearance, 1.0);
            AddPosition(ws.nodes[k], p.x() - goal.x(), p.y() - goal.y(),
                        0.2 * o.dt() + (i + 1 == o.steps()));
            const Action active =
                i < branch.switch_step ? tree.action : branch.next;
            gains[i * n + k] = Eliminate(path[i], path[i + 1], o, damping,
                                         active == kBrake, ws.nodes[k]);
            ws.nodes[k] *= ws.mass[k];
        }
        ws.children.swap(ws.nodes);
    }
}

std::vector<Gain> RiccatiSolver::Backward(const TreeTopology& topology,
                                          const Decision& tree,
                                          const Point& goal, const Options& o,
                                          const std::vector<Scenario>& scenes,
                                          const ClearanceCheck& clearance) {
    std::vector<Gain> gains;
    Backward(topology, tree, goal, o, scenes, 0.1, gains, clearance);
    return gains;
}
}  // namespace autonomy::planning::behavior::detail
