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
 * @file corridor.cpp
 * @brief Fit quintic references inside EPSILON SSC tubes (implementation).
 */
#include "autonomy/planning/behavior/optimizer/corridor.hpp"

#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include "autonomy/planning/behavior/model/motion.hpp"
#include "autonomy/planning/behavior/model/scene.hpp"
#include "autonomy/planning/behavior/optimizer/ssc_corridor.hpp"
#include "autonomy/planning/behavior/policy/topology.hpp"

namespace autonomy::planning::behavior::detail {
bool CorridorSmoother::FitBranch(Branch& branch, const Options& o,
                                 const Scenario& scene, const MapCheck& map,
                                 int fixed, const std::vector<double>* trunk_ax,
                                 const std::vector<double>* trunk_ay,
                                 std::vector<double>* out_ax,
                                 std::vector<double>* out_ay) {
    if (!SscCorridor::Build(branch, o, scene, map, branch.corridor))
        return false;
    return Solve(branch, o, fixed, trunk_ax, trunk_ay, out_ax, out_ay);
}

// Solve the fixed-knot quintic jerk QP in normalized interval time.
// For one segment the acceleration block of the half Hessian is
// [9,-3; -3,9]. Endpoint velocities follow the sampled robot heading.
// Box bounds inscribe the circular tube, so the two axes separate.
bool CorridorSmoother::Solve(Branch& branch, const Options& o, int fixed,
                             const std::vector<double>* trunk_ax,
                             const std::vector<double>* trunk_ay,
                             std::vector<double>* out_ax,
                             std::vector<double>* out_ay) {
    using Vec = Eigen::Vector2d;
    const int n = o.steps();
    const auto& path = branch.trajectory;
    const double width = o.corridor_radius() / std::sqrt(2.);
    const double limit = o.acceleration() * o.dt() * o.dt() / std::sqrt(2.);
    std::vector<Vec> x(n + 1), v(n + 1), acc(n + 1, Vec::Zero()),
        rhs(n + 1, Vec::Zero());
    std::vector<Vec> lo(n + 1, Vec::Constant(-limit)),
        hi(n + 1, Vec::Constant(limit));
    for (int k = 0; k <= n; ++k) {
        const auto& state = path[k];
        x[k] << state.position.x(), state.position.y();
        v[k] = state.speed * o.dt() *
               Vec(std::cos(state.yaw), std::sin(state.yaw));
        // Anchor knot 0, the split knot (k == fixed), and saturated speed
        // knots; interior shared-trunk knots (1 <= k < fixed) optimize once on
        // branch 0 and lock to the solved trunk acceleration on other branches.
        if (k == 0 || k == fixed || state.speed == 0 ||
            state.speed >= o.max_speed() - 1e-10) {
            lo[k] = hi[k] = Vec::Zero();
        } else if (k < fixed) {
            if (trunk_ax && trunk_ay &&
                k < static_cast<int>(trunk_ax->size())) {
                acc[k] = Vec((*trunk_ax)[k], (*trunk_ay)[k]);
                lo[k] = hi[k] = acc[k];
            } else if (!out_ax) {
                lo[k] = hi[k] = Vec::Zero();
            }
        }
    }
    for (int i = 0; i < n; ++i) {
        const Vec d = x[i + 1] - x[i];
        rhs[i] += 60 * d - 36 * v[i] - 24 * v[i + 1];
        rhs[i + 1] += -60 * d + 24 * v[i] + 36 * v[i + 1];
        const auto& cube = branch.corridor[i];
        const Vec cube_lb(cube.x_lb, cube.y_lb);
        const Vec cube_ub(cube.x_ub, cube.y_ub);
        for (int k = i; k <= i + 1; ++k) {
            const Vec tangent = (k == i ? 0.2 : -0.2) * v[k];
            const Vec outer = x[k] + tangent;
            if (o.ssc_max_inflate() > o.corridor_radius()) {
                // Enforce EPSILON convex-hull containment inside the inflated
                // anisotropic cube: P1, P4 in cube and P2, P3 in cube.
                if ((outer.array() < cube_lb.array()).any() ||
                    (outer.array() > cube_ub.array()).any())
                    return false;
                lo[k] = lo[k].cwiseMax(20.0 * (cube_lb - x[k] - 2.0 * tangent));
                hi[k] = hi[k].cwiseMin(20.0 * (cube_ub - x[k] - 2.0 * tangent));
            } else {
                const Vec error = (k == i ? 1. : -1.) * (v[k] - d) / 5.;
                if (error.norm() > o.corridor_radius())
                    return false;
                // Inner handle deviation from the chord is 2*error + acc/20.
                lo[k] = lo[k].cwiseMax(20 * (Vec::Constant(-width) - 2 * error));
                hi[k] = hi[k].cwiseMin(20 * (Vec::Constant(width) - 2 * error));
            }
            if ((lo[k].array() > hi[k].array()).any())
                return false;
        }
    }
    // Strict diagonal dominance makes projected Gauss-Seidel inexpensive.
    const int start_k = out_ax ? 1 : (fixed + 1);
    for (int sweep = 0; sweep < 24; ++sweep) {
        double delta = 0;
        for (int k = start_k; k <= n; ++k) {
            Vec candidate = rhs[k] + 3 * acc[k - 1];
            if (k < n)
                candidate += 3 * acc[k + 1];
            candidate = (candidate / (k == n ? 9. : 18.))
                            .cwiseMax(lo[k])
                            .cwiseMin(hi[k]);
            delta = std::max(delta, (candidate - acc[k]).norm());
            acc[k] = candidate;
        }
        if (delta <= 1e-10)
            break;
        if (sweep == 23)
            return false;
    }
    if (out_ax && out_ay) {
        out_ax->resize(n + 1);
        out_ay->resize(n + 1);
        for (int k = 0; k <= n; ++k) {
            (*out_ax)[k] = acc[k].x();
            (*out_ay)[k] = acc[k].y();
        }
    }
    branch.reference.clear();
    branch.reference.reserve(n);
    const double max_omega_step = o.max_yaw_rate() * o.dt();
    for (int i = 0; i < n; ++i) {
        QuinticSegment segment;
        std::array<Vec, 6> ctrl;
        ctrl[0] = x[i];
        ctrl[5] = x[i + 1];
        for (int k = i; k <= i + 1; ++k) {
            const Vec tangent = (k == i ? .2 : -.2) * v[k];
            const Vec outer = x[k] + tangent;
            const Vec inner = x[k] + 2 * tangent + acc[k] / 20.;
            if (!outer.allFinite() || !inner.allFinite())
                return false;
            Point& first = k == i ? segment.first : segment.fourth;
            Point& second = k == i ? segment.second : segment.third;
            first.set_x(outer.x());
            first.set_y(outer.y());
            second.set_x(inner.x());
            second.set_y(inner.y());
            if (k == i) {
                ctrl[1] = outer;
                ctrl[2] = inner;
            } else {
                ctrl[4] = outer;
                ctrl[3] = inner;
            }
        }
        // Certify continuous yaw-rate / curvature feasibility along the quintic.
        for (double t : {0.25, 0.5, 0.75}) {
            const double u = 1.0 - t;
            const Vec d1 =
                5.0 * (u * u * u * u * (ctrl[1] - ctrl[0]) +
                       4.0 * u * u * u * t * (ctrl[2] - ctrl[1]) +
                       6.0 * u * u * t * t * (ctrl[3] - ctrl[2]) +
                       4.0 * u * t * t * t * (ctrl[4] - ctrl[3]) +
                       t * t * t * t * (ctrl[5] - ctrl[4]));
            const Vec d2 =
                20.0 * (u * u * u * (ctrl[2] - 2.0 * ctrl[1] + ctrl[0]) +
                        3.0 * u * u * t * (ctrl[3] - 2.0 * ctrl[2] + ctrl[1]) +
                        3.0 * u * t * t * (ctrl[4] - 2.0 * ctrl[3] + ctrl[2]) +
                        t * t * t * (ctrl[5] - 2.0 * ctrl[4] + ctrl[3]));
            const double v2 = d1.squaredNorm();
            if (v2 > 1e-4) {
                // Reject cusps/sharp kinks while allowing Hermite peak factor
                // (~1.5x) on segments that already turn at max_yaw_rate.
                const double omega_step =
                    std::abs(d1.x() * d2.y() - d1.y() * d2.x()) / v2;
                if (omega_step > 2.0 * max_omega_step + 1e-6)
                    return false;
            }
        }
        branch.reference.push_back(std::move(segment));
    }
    return true;
}

void CorridorSmoother::Fit(Decision& tree, const Options& o,
                           const std::vector<Scenario>& scenes,
                           const MapCheck& map) {
    TreeTopology topology(tree, o.steps());
    const int count = static_cast<int>(tree.branches.size());
    std::vector<int> fixed(count, 1);
    for (int i = 1; i < o.steps(); ++i) {
        for (int j = 1; j < count; ++j) {
            const int owner = topology.Owner(i, j);
            if (owner != j)
                fixed[owner] = fixed[j] = i + 1;
        }
    }
    // Step 1: Build per-branch anisotropic SSC cubes.
    for (int j = 0; j < count; ++j) {
        if (!SscCorridor::Build(tree.branches[j], o, scenes[j], map,
                                tree.branches[j].corridor)) {
            for (auto& branch : tree.branches) {
                branch.reference.clear();
                branch.corridor.clear();
            }
            return;
        }
    }
    // Step 2: Intersect SSC cubes on shared tree segments so the shared trunk
    //         remains simultaneously feasible under every scenario.
    for (int i = 0; i < o.steps(); ++i) {
        for (int j = 1; j < count; ++j) {
            const int owner = topology.Owner(i, j);
            if (owner == j)
                continue;
            auto& a = tree.branches[owner].corridor[i];
            const auto& b = tree.branches[j].corridor[i];
            a.x_lb = std::max(a.x_lb, b.x_lb);
            a.x_ub = std::min(a.x_ub, b.x_ub);
            a.y_lb = std::max(a.y_lb, b.y_lb);
            a.y_ub = std::min(a.y_ub, b.y_ub);
            if (a.x_lb > a.x_ub || a.y_lb > a.y_ub) {
                for (auto& branch : tree.branches) {
                    branch.reference.clear();
                    branch.corridor.clear();
                }
                return;
            }
        }
        for (int j = 1; j < count; ++j) {
            const int owner = topology.Owner(i, j);
            if (owner != j)
                tree.branches[j].corridor[i] = tree.branches[owner].corridor[i];
        }
    }
    // Step 3: Solve branch 0 first (allowing smooth shared-trunk accelerations)
    //         and lock shared interior knots on subsequent branches.
    std::vector<double> trunk_ax, trunk_ay;
    for (int j = 0; j < count; ++j) {
        const bool is_root = (j == 0);
        if (!Solve(tree.branches[j], o, fixed[j],
                   is_root ? nullptr : &trunk_ax,
                   is_root ? nullptr : &trunk_ay,
                   is_root ? &trunk_ax : nullptr,
                   is_root ? &trunk_ay : nullptr)) {
            for (auto& branch : tree.branches) {
                branch.reference.clear();
                branch.corridor.clear();
            }
            return;
        }
    }
}

}  // namespace autonomy::planning::behavior::detail
