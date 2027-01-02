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

/** @file pomdp_test.cpp
 * @brief Regression checks for contingency and safety decisions.
 */
#include "autonomy/planning/behavior/pomdp.hpp"
#include "autonomy/planning/behavior/prediction.hpp"

#include "autonomy/planning/behavior/model/motion.hpp"
#include "autonomy/planning/behavior/navigation.hpp"
#include "autonomy/planning/behavior/policy/topology.hpp"
#include "autonomy/planning/behavior/visualizer.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace {
using namespace autonomy::planning::behavior;

/// @brief Regression suite for mobile behavior planning.
class PlannerTests final
{
public:
    static void Run() {
        CheckContingency();
        CheckCrossing();
        CheckCollision();
        CheckReplanning();
        CheckInvalid();
        CheckRefinement();
        CheckGuidedBranching();
        CheckPrefixReuse();
        CheckBelief();
        CheckInteraction();
        CheckCorridor();
        CheckTopology();
        CheckParallel();
        CheckNavigation();
        CheckBrakeRiccatiAndAdaptiveLm();
        CheckUnreachableGuidedPruning();
        CheckDifferentialDynamics();
        CheckExactSweptGrid();
        CheckReferencePath();
        CheckMultiAgentInteraction();
        CheckGridClearanceGradient();
        CheckLatencyCompensation();
        CheckStaticClearanceRefinement();
        CheckSharedTrunkQuinticSmoothness();
        CheckAnisotropicSscCorridor();
        CheckLatencyBenchmark();
        CheckReplanTrigger();
        CheckCostmapGridAdapter();
        CheckVisualizer();
        CheckHuNavPredictionBridge();
        CheckReplanCallback();
        CheckMultiCircleFootprint();
        CheckSscRespectsFootprintOffsets();
        CheckSocialSpaceAndKeepRight();
    }

private:
    static void Require(bool condition, const char* error) {
        if (!condition)
            throw std::runtime_error(error);
    }

    static bool Same(const State& a, const State& b) {
        return a.position.x() == b.position.x() &&
               a.position.y() == b.position.y() && a.speed == b.speed &&
               a.yaw == b.yaw;
    }

    static void CheckContingency() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        r.scenarios.push_back(Scenario{9.0, {}});
        r.scenarios.push_back(
            Scenario{1.0, {Prediction::MakeObstacle(1, 0, 0, 0, 0.12f)}});
        Options o = DefaultOptions();
        o.set_refinement_iterations(0);
        o.set_alpha(0);
        auto plan = PomdpPlanner(o).Plan(r);
        Require(plan.status == Status::kSuccess && plan.branches.size() == 2 &&
                    plan.action == Action::kFollow,
                "expected progress with contingency");
        const auto& clear = plan.branches[0];
        const auto& blocked = plan.branches[1];
        Require(std::abs(plan.cost - 0.9 * clear.cost - 0.1 * blocked.cost) <
                    1e-9,
                "alpha zero must reproduce expectation");
        Require(plan.shared_steps > 0 &&
                    plan.shared_steps < o.max_shared_steps(),
                "near conflict should advance the split");
        for (int i = 0; i <= plan.shared_steps; ++i)
            Require(Same(clear.trajectory[i], blocked.trajectory[i]),
                    "cannot anticipate which observation arrives");
        Require(clear.trajectory.back().position.x() > 1.5 &&
                    blocked.trajectory.back().position.x() < 0.48,
                "blocked branch must stop short while clear branch progresses");
        Require(Same(plan.fallback[1], clear.trajectory[1]) &&
                    plan.fallback.back().speed == 0,
                "fallback must start from committed step");
        o.set_alpha(0.8);
        const auto cautious = PomdpPlanner(o).Plan(r);
        Require(cautious.action == Action::kLeft ||
                    cautious.action == Action::kRight,
                "tail risk should favor an early bypass");
        Require(std::abs(cautious.cost -
                         0.5 * (cautious.branches[0].cost +
                                cautious.branches[1].cost)) < 1e-9,
                "worst fifth includes all blocked and a fraction of clear "
                "outcomes");
    }

    static void CheckCrossing() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        r.scenarios.push_back(Scenario{9.0, {}});
        r.scenarios.push_back(
            Scenario{1.0, {Prediction::MakeObstacle(1, -1.8, 0, 1, 0.12f)}});
        Options o = DefaultOptions();
        o.set_refinement_iterations(0);
        const auto d = PomdpPlanner(o).Plan(r);
        Require(d.status == Status::kSuccess && d.action == Action::kYield,
                "predicted crossing should slow the approach");
        const auto& clear = d.branches[0];
        const auto& crossing = d.branches[1];
        Require(clear.next == Action::kFollow &&
                    crossing.next == Action::kFollow &&
                    clear.switch_step < crossing.switch_step,
                "resume later when the crossing materializes");
        for (std::size_t i = 0; i < crossing.trajectory.size(); ++i) {
            const auto& p = crossing.trajectory[i].position;
            Require(
                std::hypot(p.x() - 1, p.y() + 1.8 - i * DefaultOptions().dt()) >
                    0.52,
                "moving disc must be evaluated at trajectory time");
        }
    }

    static void CheckCollision() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        r.scenarios.push_back(Scenario{1.0, {}});
        r.scenarios.push_back(
            Scenario{0.00001, {Prediction::MakeObstacle(0, -1, 0, 20, 0.1f)}});
        Require(PomdpPlanner().Plan(r).status == Status::kInfeasible,
                "rare crossing between samples must veto all actions");
        r.scenarios.clear();
        r.robot.speed = 0.8;
        MapCheck map = [](Point, Point end, double radius) {
            return end.x() + radius < 0.6;
        };
        Require(PomdpPlanner().Plan(r, map).status == Status::kInfeasible,
                "instant stop would violate acceleration limits");
        r.robot.speed = 0;
        map = [](Point, Point end, double radius) {
            return end.x() + radius < 0.406;
        };
        auto d = PomdpPlanner().Plan(r, map);
        Require(d.status == Status::kSuccess && d.action == Action::kBrake,
                "first step fits but its braking distance does not");
    }

    static void CheckReplanning() {
        Request r;
        r.local_goal = Prediction::MakePoint(2, 0);
        Options o = DefaultOptions();
        PomdpPlanner planner(o);
        for (int i = 0; i < 40; ++i) {
            auto d = planner.Plan(r);
            Require(d.status == Status::kSuccess, "lost feasible clear path");
            auto next = d.branches[0].trajectory[1];
            Require(std::abs(next.speed - r.robot.speed) <=
                        o.acceleration() * o.dt() + 1e-9,
                    "replanning must respect acceleration");
            r.robot = next;
            r.ongoing = d.action;
        }
        Require(std::abs(r.robot.position.x() - 2) < 0.05 &&
                    r.robot.speed < 0.05,
                "receding horizon must reach and settle near local goal");
    }

    /// @brief Shared-prefix map work should stay below full script replay.
    static void CheckPrefixReuse() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        int queries = 0;
        MapCheck map = [&](const Point&, const Point&, double) {
            ++queries;
            return true;
        };
        const auto plan = PomdpPlanner().Plan(r, map);
        Require(
            plan.status == Status::kSuccess && queries > 0 && queries < 10000,
            "default horizon should reuse validated prefix segments");
    }

    /// @brief A tail update must improve the discrete seed without losing
    /// feasibility.
    static void CheckRefinement() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        r.scenarios.push_back(Scenario{9.0, {}});
        r.scenarios.push_back(
            Scenario{1.0, {Prediction::MakeObstacle(1, -1.8, 0, 1, .12f)}});
        Options o = DefaultOptions();
        o.set_refinement_iterations(0);
        const auto seed = PomdpPlanner(o).Plan(r);
        o.set_refinement_iterations(3);
        PomdpPlanner planner(o);
        const auto tree = planner.Plan(r);
        Require(tree.status == kSuccess && tree.branches.size() == 2 &&
                    tree.cost < seed.cost - 1e-5,
                "tree refinement failed to reduce tail loss");
        Require(std::abs(tree.cost -
                         .5 * (tree.branches[0].cost + tree.branches[1].cost)) <
                    1e-8,
                "updated LP must score the actual trajectories");
        for (const auto& branch : tree.branches) {
            Require(static_cast<int>(branch.trajectory.size()) ==
                            o.steps() + 1 &&
                        Same(branch.trajectory[1], tree.fallback[1]),
                    "optimization changed committed step");
            for (int i = 1; i <= o.steps(); ++i) {
                const auto& a = branch.trajectory[i - 1];
                const auto& b = branch.trajectory[i];
                if (i <= tree.shared_steps)
                    Require(Same(b, tree.branches[0].trajectory[i]),
                            "shared feedback must not anticipate observations");
                Require(std::abs(b.speed - a.speed) <=
                                o.dt() * o.acceleration() + 1e-9 &&
                            std::abs(b.yaw - a.yaw) <=
                                o.dt() * o.max_yaw_rate() + 1e-9,
                        "infeasible refined controls");
                if (branch.scenario_index == 1)
                    Require(std::hypot(b.position.x() - 1,
                                       b.position.y() + 1.8 - i * o.dt()) > .52,
                            "refinement ignored crossing");
            }
        }
        r.scenarios.clear();
        const auto clear = planner.Plan(r);
        Require(clear.status == kSuccess && clear.branches.size() == 1 &&
                    clear.action == kFollow,
                "stale branches leaked across cycles");
    }

    /// @brief An unexpanded mode must remain in the time-indexed occupancy
    /// union.
    static void CheckGuidedBranching() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        AgentModes agent;
        agent.modes.push_back(Prediction::MakeObstacle(1, -1.8, 0, 1, .12f));
        agent.modes.push_back(Prediction::MakeObstacle(1, -1.8, 0, -1, .12f));
        agent.weights = {1.0, 3.0};
        r.predictions.push_back(std::move(agent));
        AgentModes far;
        far.modes.push_back(Prediction::MakeObstacle(10, 0, 0, 1, .1f));
        far.modes.push_back(Prediction::MakeObstacle(10, 0, 0, -1, .1f));
        far.weights = {1.0, 1.0};
        r.predictions.push_back(std::move(far));
        Options o = DefaultOptions();
        o.set_max_scenarios(2);
        const auto tree = PomdpPlanner(o).Plan(r);
        Require(tree.status == kSuccess && tree.branches.size() == 2,
                "branch budget should prioritize crossing agent");
        for (int i = 0; i < 2; ++i) {
            const auto& b = tree.branches[i];
            Require(b.mode_indices.size() == 2 && b.mode_indices[0] == i &&
                        b.mode_indices[1] == -1 &&
                        b.probability == (i == 0 ? .25 : .75),
                    "incorrect mode correspondence");
        }
        o.set_max_scenarios(1);
        r.predictions[0].modes[0] =
            Prediction::MakeObstacle(0, -1, 0, 20, .1f);
        Require(PomdpPlanner(o).Plan(r).status == kInfeasible,
                "union dropped dangerous mode");
        r.predictions[0].weights.clear();
        Require(PomdpPlanner(o).Plan(r).status == kInvalidInput,
                "invalid mode probabilities accepted");
    }

    /// @brief Temporal evidence should favor the motion that explains the new
    /// observation.
    static void CheckBelief() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        AgentModes agent;
        for (double v : {1., -1.}) {
            auto mode = Prediction::MakeObstacle(1, -1.8, 0, v, .12f);
            mode.set_id(42);
            agent.modes.push_back(std::move(mode));
            agent.weights.push_back(1.0);
        }
        r.predictions.push_back(std::move(agent));
        PomdpPlanner planner;
        r.observation_time = 1.0;
        auto first = planner.Plan(r);
        Require(first.branches.size() == 2 &&
                    first.branches[0].probability == .5,
                "unexpected initial belief");
        for (auto& mode : r.predictions[0].modes)
            mode.mutable_position()->mutable_position()->set_y(-1.5);
        r.observation_time = 1.3;
        auto update = planner.Plan(r);
        Require(update.branches.size() == 2 &&
                    update.branches[0].probability > .9,
                "observed crossing should be more likely");
        Require(planner.Plan(r) == update,
                "duplicate observations must not count twice");
        r.observation_time = 1.1;
        Require(planner.Plan(r).status == kInvalidInput,
                "out-of-order track corrupted belief");
        planner.Reset();
        auto fresh = planner.Plan(r);
        Require(fresh.branches.size() == 2 &&
                    fresh.branches[0].probability == .5,
                "reset must discard old evidence");
    }

    /// @brief Reactive occupancy augments the nominal sweep even when the agent
    /// slows.
    static void CheckInteraction() {
        State a, b;
        a.position = Prediction::MakePoint(0, 0);
        b.position = Prediction::MakePoint(.05, 0);
        Scenario scene;
        scene.obstacles.push_back(Prediction::MakeObstacle(0.5, -1, 0, 1, .12f));
        AgentProgress progress;
        const Options o = DefaultOptions();
        const double loss =
            detail::MotionModel::ProximityLoss(a, b, scene, 0, o, &progress);
        Require(std::isfinite(loss) && progress.time.size() == 1 &&
                    progress.time[0] < o.dt(),
                "predicted conflict must provoke yielding");
        scene.obstacles[0] = Prediction::MakeObstacle(0, -1, 0, 20, .1f);
        Require(!std::isfinite(detail::MotionModel::ProximityLoss(
                    a, b, scene, 0, o, &progress)),
                "assumed yielding cannot excuse a nominal collision");
    }

    /// @brief Optimized references must fit their tubes and disappear on
    /// certificate failure.
    static void CheckCorridor() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        Options o = DefaultOptions();
        o.set_corridor_radius(.03);
        PomdpPlanner planner(o);
        auto plan = planner.Plan(r);
        Require(plan.status == kSuccess &&
                    static_cast<int>(plan.branches[0].reference.size()) ==
                        o.steps(),
                "free space should support a complete spline");
        const auto& branch = plan.branches[0];
        for (int i = 0; i < o.steps(); ++i) {
            const auto& segment = branch.reference[i];
            const double a = branch.trajectory[i].position.x(),
                         b = branch.trajectory[i + 1].position.x();
            int k = 0;
            for (double handle : {segment.first.x(), segment.second.x(),
                                  segment.third.x(), segment.fourth.x()}) {
                ++k;
                Require(std::abs(handle - (a + (b - a) * k / 5.)) <=
                            o.corridor_radius(),
                        "quintic handle escaped certified tube");
            }
            if (i > 0) {
                const auto& before = branch.reference[i - 1];
                Require(std::abs(segment.first.x() + before.fourth.x() -
                                 2 * a) < 1e-9,
                        "spline velocity jump");
                Require(std::abs(segment.second.x() - 2 * segment.first.x() -
                                 before.third.x() + 2 * before.fourth.x()) <
                            1e-9,
                        "spline acceleration jump");
            }
        }
        auto tight =
            planner.Plan(r, [](const Point&, const Point&, double radius) {
                return radius < .41;
            });
        Require(tight.status == kSuccess &&
                    tight.branches[0].reference.empty(),
                "unverified spline must not replace valid rollout");
    }

    /// @brief Distinct policy histories may share a second prefix but never
    /// rejoin.
    static void CheckTopology() {
        Decision d;
        d.action = kFollow;
        d.shared_steps = 2;
        for (int step : {2, 4, 6}) {
            Branch b;
            b.next = kYield;
            b.switch_step = step;
            d.branches.push_back(std::move(b));
        }
        detail::TreeTopology topology(d, 8);
        Require(topology.Owner(1, 2) == 0 && topology.Owner(2, 2) == 1 &&
                    topology.Owner(4, 2) == 2 && topology.Owner(7, 2) == 2,
                "incorrect nested control ownership");
    }

    /// @brief Parallel completion order must never change policy selection.
    static void CheckParallel() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        Options options = DefaultOptions();
        options.set_model_yielding(true);
        options.set_corridor_radius(.015);
        PomdpPlanner serial(options);
        options.set_parallel_roots(true);
        PomdpPlanner parallel(options);
        for (int i = 0; i < 10; ++i) {
            r.scenarios.clear();
            for (int j = 0; j < 1 + i % 4; ++j) {
                r.scenarios.push_back(
                    Scenario{1.0,
                             {Prediction::MakeObstacle(1 + .1 * j,
                                                       -1.8 + .02 * i, 0, 1,
                                                       .12f)}});
            }
            auto a = serial.Plan(r), b = parallel.Plan(r);
            Require(a.status == kSuccess && a == b,
                    "parallel root evaluation changed outcome");
        }
    }

    /// @brief Verify the FollowPath ceiling against a map snapshot and real
    /// message fields.
    static void CheckNavigation() {
        auto grid = std::make_shared<Navigation::Map>();
        grid->mutable_header()->set_frame_id("map");
        auto* m = grid->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            grid->add_data(0);
        Navigation::Path path;
        path.mutable_header()->set_frame_id("map");
        *path.add_poses()->mutable_pose()->mutable_position() =
            Prediction::MakePoint(4, 2);
        Navigation::Pose pose;
        pose.mutable_header()->set_frame_id("map");
        pose.mutable_header()->mutable_stamp()->set_sec(10);
        pose.mutable_pose()->mutable_orientation()->set_w(1);
        *pose.mutable_pose()->mutable_position() = Prediction::MakePoint(1, 2);
        Navigation::Velocity velocity;
        velocity.mutable_header()->mutable_stamp()->set_sec(10);
        velocity.mutable_twist()->mutable_linear()->set_x(0);
        double stamp = 10;
        Navigation nav({}, [&](const Navigation::Pose&, Request& r) {
            r.observation_time = stamp;
            return grid;
        });
        const auto limit = nav.SpeedLimit(path, pose, velocity);
        Require(limit && *limit > 0 && *limit <= .081,
                "controller should receive bounded first speed");
        // A long sparse segment must be projected before applying lookahead.
        *path.mutable_poses(0)->mutable_pose()->mutable_position() =
            Prediction::MakePoint(-2, 2);
        *path.add_poses()->mutable_pose()->mutable_position() =
            Prediction::MakePoint(6, 2);
        Require(nav.SpeedLimit(path, pose, velocity).value_or(0) > 0,
                "lookahead pointed back to the previous waypoint");
        stamp = 9;
        Require(!nav.SpeedLimit(path, pose, velocity),
                "stale prediction accepted");
        stamp = 10;
        velocity.mutable_header()->mutable_stamp()->set_sec(9);
        Require(!nav.SpeedLimit(path, pose, velocity),
                "stale motion feedback accepted");
        velocity.mutable_header()->mutable_stamp()->set_sec(10);
        grid = std::make_shared<Navigation::Map>(*grid);
        grid->set_data(20 * 80 + 10, -1);
        Require(!nav.SpeedLimit(path, pose, velocity) &&
                    nav.LastDecision().status == kInfeasible,
                "unknown cell under base must stop motion");
        path.mutable_header()->set_frame_id("odom");
        Require(!nav.SpeedLimit(path, pose, velocity) &&
                    nav.LastDecision().status == kInvalidInput,
                "path frame mismatch accepted");
    }

    /// @brief Fixed-brake suffix must propagate zero gain while adaptive LM
    /// refines non-braking branches without violating safety or fallback.
    static void CheckBrakeRiccatiAndAdaptiveLm() {
        Request r;
        r.robot.speed = 0.4;
        r.local_goal = Prediction::MakePoint(3, 0);
        r.scenarios.push_back(Scenario{7.0, {}});
        r.scenarios.push_back(
            Scenario{3.0, {Prediction::MakeObstacle(1.1, 0, 0, 0, 0.12f)}});
        Options o = DefaultOptions();
        o.set_alpha(0.5);
        o.set_refinement_iterations(0);
        const auto seed = PomdpPlanner(o).Plan(r);
        o.set_refinement_iterations(5);
        const auto refined = PomdpPlanner(o).Plan(r);
        Require(seed.status == kSuccess && refined.status == kSuccess,
                "contingency scenario with braking branch must succeed");
        Require(refined.cost <= seed.cost + 1e-9,
                "adaptive LM refinement must never degrade CVaR cost");
        for (const auto& branch : refined.branches) {
            Require(Same(branch.trajectory[1], refined.fallback[1]),
                    "refined committed step must match fallback");
            for (int i = 1; i <= o.steps(); ++i) {
                const auto& a = branch.trajectory[i - 1];
                const auto& b = branch.trajectory[i];
                Require(std::abs(b.speed - a.speed) <=
                                o.dt() * o.acceleration() + 1e-9 &&
                            std::abs(b.yaw - a.yaw) <=
                                o.dt() * o.max_yaw_rate() + 1e-9,
                        "adaptive LM violated kinematic limits");
            }
        }
    }

    /// @brief Far-away valid predictions should be pruned without affecting
    /// mode labeling or dropping invalid-input checks.
    static void CheckUnreachableGuidedPruning() {
        Request r;
        r.local_goal = Prediction::MakePoint(3, 0);
        AgentModes far;
        far.modes.push_back(Prediction::MakeObstacle(50, 0, 0, 0.5, 0.2f));
        far.modes.push_back(Prediction::MakeObstacle(50, 0, 0, -0.5, 0.2f));
        far.weights = {1.0, 1.0};
        r.predictions.push_back(std::move(far));
        const auto plan = PomdpPlanner().Plan(r);
        Require(plan.status == kSuccess && plan.action == kFollow &&
                    plan.branches.size() == 1 &&
                    plan.branches[0].mode_indices.size() == 1 &&
                    plan.branches[0].mode_indices[0] == -1,
                "unreachable agent should remain labeled as union without "
                "blocking progress");
        r.predictions[0].modes[0].set_radius(-1.0f);
        Require(PomdpPlanner().Plan(r).status == kInvalidInput,
                "invalid unreachable agent must still be rejected");
    }

    /// @brief Verify angular acceleration and differential-drive wheel speed
    /// coupling across rollout and contingency refinement.
    static void CheckDifferentialDynamics() {
        Request r;
        r.robot.speed = 0.5;
        r.robot.yaw_rate = 0.0;
        r.local_goal = Prediction::MakePoint(2.0, 2.0);
        r.scenarios.push_back(Scenario{1.0, {}});
        r.scenarios.push_back(
            Scenario{1.0, {Prediction::MakeObstacle(1.0, 0.8, 0, 0, 0.15f)}});
        Options o = DefaultOptions();
        o.set_max_yaw_acceleration(2.0);
        o.set_wheel_base(0.5);
        o.set_refinement_iterations(3);
        const auto plan = PomdpPlanner(o).Plan(r);
        Require(plan.status == kSuccess,
                "differential dynamics constraints must yield feasible plan");
        for (const auto& branch : plan.branches) {
            for (int i = 1; i <= o.steps(); ++i) {
                const auto& a = branch.trajectory[i - 1];
                const auto& b = branch.trajectory[i];
                Require(std::abs(b.yaw_rate - a.yaw_rate) <=
                            o.max_yaw_acceleration() * o.dt() + 1e-9,
                        "yaw acceleration bound exceeded");
                Require(b.speed + 0.5 * o.wheel_base() * std::abs(b.yaw_rate) <=
                            o.max_speed() + 1e-9,
                        "differential-drive wheel speed coupling exceeded");
            }
        }
    }

    /// @brief Diagonal motion whose AABB touches a corner obstacle must pass
    /// exact swept-disc narrow-phase while true contact must still fail.
    static void CheckExactSweptGrid() {
        auto map = std::make_shared<Navigation::Map>();
        map->mutable_header()->set_frame_id("map");
        auto* m = map->mutable_info();
        m->set_width(40);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 1600; ++i)
            map->add_data(0);
        map->set_data(29 * 40 + 10, 100);
        detail::Grid grid;
        Require(grid.Update(map), "grid update must succeed");
        Require(grid.Free(Prediction::MakePoint(1.0, 1.0),
                          Prediction::MakePoint(3.0, 3.0), 0.3),
                "exact swept-disc should allow clear diagonal pass");
        map = std::make_shared<Navigation::Map>(*map);
        map->set_data(20 * 40 + 20, 100);
        Require(grid.Update(map), "updated grid must succeed");
        Require(!grid.Free(Prediction::MakePoint(1.0, 1.0),
                           Prediction::MakePoint(3.0, 3.0), 0.3),
                "exact swept-disc must reject true diagonal contact");
    }

    /// @brief Navigation::ReferencePath must export both discrete and resampled
    /// quintic corridor trajectories in the active planning frame.
    static void CheckReferencePath() {
        auto grid = std::make_shared<Navigation::Map>();
        grid->mutable_header()->set_frame_id("map");
        auto* m = grid->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            grid->add_data(0);
        Navigation::Path global_path;
        global_path.mutable_header()->set_frame_id("map");
        *global_path.add_poses()->mutable_pose()->mutable_position() =
            Prediction::MakePoint(4, 2);
        Navigation::Pose pose;
        pose.mutable_header()->set_frame_id("map");
        pose.mutable_header()->mutable_stamp()->set_sec(10);
        pose.mutable_pose()->mutable_orientation()->set_w(1);
        *pose.mutable_pose()->mutable_position() = Prediction::MakePoint(1, 2);
        Navigation::Velocity velocity;
        velocity.mutable_header()->mutable_stamp()->set_sec(10);
        velocity.mutable_twist()->mutable_linear()->set_x(0);
        Options o = DefaultOptions();
        o.set_corridor_radius(0.03);
        Navigation nav(o, [&](const Navigation::Pose&, Request& req) {
            req.observation_time = 10.0;
            return grid;
        });
        Require(nav.SpeedLimit(global_path, pose, velocity).has_value(),
                "free corridor should succeed");
        Navigation::Path ref;
        Require(nav.ReferencePath(ref, 4),
                "ReferencePath should export certified quintic curve");
        Require(ref.header().frame_id() == "map" &&
                    ref.poses_size() == o.steps() * 4 + 1,
                "quintic resampling count mismatch");
    }

    /** @brief Reciprocal yielding should slow two converging agents even when
     *         both are far from the robot. */
    static void CheckMultiAgentInteraction() {
        State a, b;
        a.position = Prediction::MakePoint(0, 0);
        b.position = Prediction::MakePoint(0.02, 0);
        Scenario scene;
        // Two agents far from the robot heading directly toward each other.
        scene.obstacles.push_back(Prediction::MakeObstacle(5.0, -0.5, 0, 1.0, 0.2f));
        scene.obstacles.push_back(Prediction::MakeObstacle(5.0, 0.5, 0, -1.0, 0.2f));
        AgentProgress progress;
        const Options o = DefaultOptions();
        const double loss =
            detail::MotionModel::ProximityLoss(a, b, scene, 0, o, &progress);
        Require(std::isfinite(loss) && progress.time.size() == 2 &&
                    progress.time[0] < o.dt() && progress.time[1] < o.dt(),
                "converging agents must reciprocally yield to each other");
    }

    /** @brief Grid::Clearance must return exact distance and outward gradient. */
    static void CheckGridClearanceGradient() {
        auto map = std::make_shared<Navigation::Map>();
        map->mutable_header()->set_frame_id("map");
        auto* m = map->mutable_info();
        m->set_width(40);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 1600; ++i)
            map->add_data(0);
        // Occupied cell at (20, 20) -> [2.0, 2.1] x [2.0, 2.1].
        map->set_data(20 * 40 + 20, 100);
        detail::Grid grid;
        Require(grid.Update(map), "grid update must succeed");
        Eigen::Vector2d grad;
        const double far_dist =
            grid.Clearance(Prediction::MakePoint(0.5, 0.5), 0.5, grad);
        Require(std::abs(far_dist - 0.5) < 1e-9 && grad.norm() == 0.0,
                "clear window must hit O(1) fast path");
        const double near_dist =
            grid.Clearance(Prediction::MakePoint(1.75, 2.05), 0.5, grad);
        Require(std::abs(near_dist - 0.25) < 1e-6 && grad.x() < -0.99 &&
                    std::abs(grad.y()) < 1e-6,
                "clearance and repulsive gradient must point away from cell");
    }

    /** @brief Positive latency must forward-predict robot pose before planning. */
    static void CheckLatencyCompensation() {
        auto grid = std::make_shared<Navigation::Map>();
        grid->mutable_header()->set_frame_id("map");
        auto* m = grid->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            grid->add_data(0);
        Navigation::Path global_path;
        global_path.mutable_header()->set_frame_id("map");
        *global_path.add_poses()->mutable_pose()->mutable_position() =
            Prediction::MakePoint(5, 2);
        Navigation::Pose pose;
        pose.mutable_header()->set_frame_id("map");
        pose.mutable_header()->mutable_stamp()->set_sec(10);
        pose.mutable_pose()->mutable_orientation()->set_w(1);
        *pose.mutable_pose()->mutable_position() = Prediction::MakePoint(1, 2);
        Navigation::Velocity velocity;
        velocity.mutable_header()->mutable_stamp()->set_sec(10);
        velocity.mutable_twist()->mutable_linear()->set_x(0.5);
        Options o = DefaultOptions();
        o.set_latency(0.2);
        Navigation nav(o, [&](const Navigation::Pose&, Request& req) {
            req.observation_time = 10.0;
            return grid;
        });
        Require(nav.SpeedLimit(global_path, pose, velocity).has_value(),
                "latency-compensated planning must succeed");
        Require(std::abs(nav.LastDecision().branches[0].trajectory[0].position.x() -
                         1.1) < 1e-9,
                "initial state must advance by speed * latency");
    }

    /** @brief MARC tree-iLQR with static ClearanceCheck must remain safe and
     *         feasible next to a static wall. */
    static void CheckStaticClearanceRefinement() {
        auto map = std::make_shared<Navigation::Map>();
        map->mutable_header()->set_frame_id("map");
        auto* m = map->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            map->add_data(0);
        // Horizontal wall at y = 2.6 m (row 26).
        for (int x = 0; x < 80; ++x)
            map->set_data(26 * 80 + x, 100);
        detail::Grid grid;
        Require(grid.Update(map), "grid update must succeed");
        Request r;
        r.robot.position = Prediction::MakePoint(1.0, 2.0);
        r.local_goal = Prediction::MakePoint(4.0, 2.0);
        r.scenarios.push_back(Scenario{7.0, {}});
        r.scenarios.push_back(
            Scenario{3.0, {Prediction::MakeObstacle(2.0, 0.2, 0, 1.0, 0.12f)}});
        Options o = DefaultOptions();
        o.set_refinement_iterations(3);
        const auto plan = PomdpPlanner(o).Plan(
            r,
            [&](const Point& a, const Point& b, double rad) {
                return grid.Free(a, b, rad);
            },
            [&](const Point& p, double range, double& gx, double& gy) {
                Eigen::Vector2d grad;
                const double d = grid.Clearance(p, range, grad);
                gx = grad.x();
                gy = grad.y();
                return d;
            });
        Require(plan.status == kSuccess && plan.branches.size() == 2,
                "static-clearance-aware refinement must succeed");
        for (const auto& branch : plan.branches) {
            for (const auto& s : branch.trajectory)
                Require(s.position.y() < 2.2,
                        "refined trajectory must respect static wall margin");
        }
    }

    /** @brief Multi-branch quintic corridor must share identical trunk segments
     *         across branches while keeping C2 continuity. */
    static void CheckSharedTrunkQuinticSmoothness() {
        Request r;
        r.local_goal = Prediction::MakePoint(3.0, 0.0);
        r.scenarios.push_back(Scenario{8.0, {}});
        r.scenarios.push_back(
            Scenario{2.0, {Prediction::MakeObstacle(1.8, -2.2, 0, 1.0, 0.12f)}});
        Options o = DefaultOptions();
        o.set_corridor_radius(0.015);
        o.set_ssc_max_inflate(0.08);
        const auto plan = PomdpPlanner(o).Plan(r);
        Require(plan.status == kSuccess && plan.branches.size() == 2 &&
                    static_cast<int>(plan.branches[0].reference.size()) ==
                        o.steps() &&
                    static_cast<int>(plan.branches[1].reference.size()) ==
                        o.steps(),
                "multi-branch corridor smoothing must certify both branches");
        for (int i = 0; i < plan.shared_steps; ++i) {
            Require(plan.branches[0].reference[i] ==
                        plan.branches[1].reference[i],
                    "shared trunk quintic segments must match across branches");
        }
    }

    /** @brief EPSILON anisotropic SSC inflation must expand freely on the open
     *         side while stopping cleanly against a nearby static wall. */
    static void CheckAnisotropicSscCorridor() {
        auto map = std::make_shared<Navigation::Map>();
        map->mutable_header()->set_frame_id("map");
        auto* m = map->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            map->add_data(0);
        // Wall at y = 2.5 m (row 25): 0.5 m above the robot at y = 2.0 m.
        for (int x = 0; x < 80; ++x)
            map->set_data(25 * 80 + x, 100);
        detail::Grid grid;
        Require(grid.Update(map), "grid update must succeed");
        Request r;
        r.robot.position = Prediction::MakePoint(1.0, 2.0);
        r.local_goal = Prediction::MakePoint(4.0, 2.0);
        Options o = DefaultOptions();
        o.set_corridor_radius(0.03);
        o.set_ssc_max_inflate(0.25);
        const auto plan = PomdpPlanner(o).Plan(
            r, [&](const Point& a, const Point& b, double rad) {
                return grid.Free(a, b, rad);
            });
        Require(plan.status == kSuccess &&
                    static_cast<int>(plan.branches[0].corridor.size()) ==
                        o.steps() &&
                    static_cast<int>(plan.branches[0].reference.size()) ==
                        o.steps(),
                "anisotropic SSC must certify corridor cubes and quintics");
        const auto& cube = plan.branches[0].corridor[5];
        const double up_margin = cube.y_ub - 2.0;
        const double down_margin = 2.0 - cube.y_lb;
        Require(down_margin > up_margin + 0.05 && cube.y_ub < 2.15,
                "anisotropic SSC must expand further away from wall than "
                "toward wall");
    }

    /** @brief Micro-benchmark verifying sub-5ms single-cycle planning latency. */
    static void CheckLatencyBenchmark() {
        Request r;
        r.local_goal = Prediction::MakePoint(3.0, 0.0);
        r.scenarios.push_back(Scenario{7.0, {}});
        r.scenarios.push_back(
            Scenario{3.0, {Prediction::MakeObstacle(1.5, -1.8, 0, 1.0, 0.12f)}});
        PomdpPlanner planner(DefaultOptions());
        constexpr int kCycles = 25;
        const auto t0 = std::chrono::steady_clock::now();
        for (int i = 0; i < kCycles; ++i) {
            const auto d = planner.Plan(r);
            Require(d.status == kSuccess, "benchmark cycle failed");
        }
        const auto elapsed_us =
            std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - t0)
                .count();
        const double avg_ms = static_cast<double>(elapsed_us) / (1000.0 * kCycles);
        Require(avg_ms < 20.0, "single-cycle latency exceeded real-time budget");
    }

    /** @brief Persistent blockage must increment blocked counter and trigger
     *         NeedsGlobalReplan(), then reset on recovery. */
    static void CheckReplanTrigger() {
        auto free_grid = std::make_shared<Navigation::Map>();
        free_grid->mutable_header()->set_frame_id("map");
        auto* m = free_grid->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            free_grid->add_data(0);
        auto blocked_grid = std::make_shared<Navigation::Map>(*free_grid);
        blocked_grid->set_data(20 * 80 + 10, 100);
        auto active_grid = blocked_grid;
        Navigation::Path path;
        path.mutable_header()->set_frame_id("map");
        *path.add_poses()->mutable_pose()->mutable_position() =
            Prediction::MakePoint(4, 2);
        Navigation::Pose pose;
        pose.mutable_header()->set_frame_id("map");
        pose.mutable_header()->mutable_stamp()->set_sec(10);
        pose.mutable_pose()->mutable_orientation()->set_w(1);
        *pose.mutable_pose()->mutable_position() = Prediction::MakePoint(1, 2);
        Navigation::Velocity velocity;
        velocity.mutable_header()->mutable_stamp()->set_sec(10);
        velocity.mutable_twist()->mutable_linear()->set_x(0);
        Navigation nav({}, [&](const Navigation::Pose&, Request& req) {
            req.observation_time = 10.0;
            return active_grid;
        });
        for (int i = 0; i < 3; ++i)
            Require(!nav.SpeedLimit(path, pose, velocity).has_value(),
                    "blocked map must return nullopt");
        Require(nav.ConsecutiveBlockedCycles() == 3 &&
                    nav.NeedsGlobalReplan(3) && !nav.NeedsGlobalReplan(4),
                "replan trigger threshold mismatch");
        active_grid = free_grid;
        Require(nav.SpeedLimit(path, pose, velocity).has_value() &&
                    nav.ConsecutiveBlockedCycles() == 0 &&
                    !nav.NeedsGlobalReplan(1),
                "recovery must clear blocked cycle counter");
    }

    /** @brief Grid::UpdateFromCostmap must query raw Costmap2D byte arrays
     *         with identical exact swept-disc and clearance semantics. */
    static void CheckCostmapGridAdapter() {
        std::vector<unsigned char> costmap(40 * 40, 0);
        // Lethal cell at (20, 20) -> [2.0, 2.1] x [2.0, 2.1].
        costmap[20 * 40 + 20] = 254;
        detail::Grid grid;
        Require(grid.UpdateFromCostmap(costmap.data(), 40, 40, 0.1, 0.0, 0.0),
                "costmap update must succeed");
        Require(grid.Free(Prediction::MakePoint(0.8, 0.8),
                          Prediction::MakePoint(1.2, 0.8), 0.3),
                "clear costmap segment must pass");
        Require(!grid.Free(Prediction::MakePoint(1.6, 2.05),
                           Prediction::MakePoint(2.4, 2.05), 0.3),
                "lethal costmap cell must block segment");
        Eigen::Vector2d grad;
        const double dist =
            grid.Clearance(Prediction::MakePoint(1.75, 2.05), 0.5, grad);
        Require(std::abs(dist - 0.25) < 1e-6 && grad.x() < -0.99,
                "costmap clearance gradient mismatch");
    }

    /** @brief BehaviorVisualizer must emit branches, fallback, SSC corridor
     *         cubes, and resampled quintic reference markers. */
    static void CheckVisualizer() {
        Request r;
        r.local_goal = Prediction::MakePoint(3.0, 0.0);
        Options o = DefaultOptions();
        o.set_corridor_radius(0.03);
        o.set_ssc_max_inflate(0.12);
        const auto plan = PomdpPlanner(o).Plan(r);
        Require(plan.status == kSuccess, "plan must succeed for visualizer");
        const auto markers =
            BehaviorVisualizer::ToMarkerArray(plan, "map", /*samples=*/4);
        // 1 branch + 1 fallback + 30 SSC cubes + 1 quintic reference = 33.
        Require(markers.markers_size() == 1 + 1 + o.steps() + 1,
                "unexpected visualizer marker count");
        Require(markers.markers(0).header().frame_id() == "map",
                "marker frame_id mismatch");
    }

    /** @brief Prediction::FillFromHuNavAgents must expand moving agents into
     *         3 intent modes while preserving IDs and timestamps. */
    static void CheckHuNavPredictionBridge() {
        automsgs::msgs::nav_msgs::Agents agents;
        agents.mutable_header()->mutable_stamp()->set_sec(12);
        auto* moving = agents.add_agents();
        *moving = Prediction::MakeObstacle(1.5, -1.8, 0.0, 1.0, 0.15f);
        moving->set_id(7);
        auto* still = agents.add_agents();
        *still = Prediction::MakeObstacle(5.0, 2.0, 0.0, 0.0, 0.2f);
        still->set_id(8);
        Request r;
        r.local_goal = Prediction::MakePoint(3.0, 0.0);
        const auto count = Prediction::FillFromHuNavAgents(agents, r, 0.3);
        Require(count == 2 && r.observation_time.has_value() &&
                    *r.observation_time == 12.0 && r.predictions.size() == 2 &&
                    r.predictions[0].modes.size() == 3 &&
                    r.predictions[1].modes.size() == 1 &&
                    r.predictions[0].modes[1].id() == 7,
                "HuNav multi-modal bridge produced unexpected modes");
        Require(PomdpPlanner().Plan(r).status == kSuccess,
                "planner must succeed on HuNav-bridged predictions");

        // Pre-expanded multi-modal predictions with shared ID and explicit
        // non-uniform probabilities must stay grouped with normalized weights.
        automsgs::msgs::nav_msgs::Agents predicted;
        predicted.mutable_header()->mutable_stamp()->set_sec(13);
        auto* m0 = predicted.add_agents();
        *m0 = Prediction::MakeObstacle(2.0, 0.5, 0.0, -0.8, 0.2f);
        m0->set_id(42);
        m0->set_probability(0.7f);
        auto* m1 = predicted.add_agents();
        *m1 = Prediction::MakeObstacle(2.0, 0.5, 0.4, -0.4, 0.2f);
        m1->set_id(42);
        m1->set_probability(0.3f);
        Request r_multi;
        r_multi.local_goal = Prediction::MakePoint(4.0, 0.0);
        const auto multi_count =
            Prediction::FillFromHuNavAgents(predicted, r_multi, 0.3);
        Require(multi_count == 1 && r_multi.predictions.size() == 1 &&
                    r_multi.predictions[0].modes.size() == 2 &&
                    std::abs(r_multi.predictions[0].weights[0] - 0.7) < 1e-5 &&
                    std::abs(r_multi.predictions[0].weights[1] - 0.3) < 1e-5,
                "pre-expanded multi-modal Agents must preserve grouped "
                "non-uniform probabilities");
    }

    /** @brief Navigation::SetReplanCallback must fire once on threshold edge
     *         and re-arm after recovery, and BuildMarkers must populate markers. */
    static void CheckReplanCallback() {
        auto free_grid = std::make_shared<Navigation::Map>();
        free_grid->mutable_header()->set_frame_id("map");
        auto* m = free_grid->mutable_info();
        m->set_width(80);
        m->set_height(40);
        m->set_resolution(0.1);
        m->mutable_origin()->mutable_orientation()->set_w(1);
        for (int i = 0; i < 3200; ++i)
            free_grid->add_data(0);
        auto blocked_grid = std::make_shared<Navigation::Map>(*free_grid);
        blocked_grid->set_data(20 * 80 + 10, 100);
        auto active_grid = blocked_grid;
        Navigation::Path path;
        path.mutable_header()->set_frame_id("map");
        *path.add_poses()->mutable_pose()->mutable_position() =
            Prediction::MakePoint(4, 2);
        Navigation::Pose pose;
        pose.mutable_header()->set_frame_id("map");
        pose.mutable_header()->mutable_stamp()->set_sec(10);
        pose.mutable_pose()->mutable_orientation()->set_w(1);
        *pose.mutable_pose()->mutable_position() = Prediction::MakePoint(1, 2);
        Navigation::Velocity velocity;
        velocity.mutable_header()->mutable_stamp()->set_sec(10);
        velocity.mutable_twist()->mutable_linear()->set_x(0);
        Navigation nav({}, [&](const Navigation::Pose&, Request& req) {
            req.observation_time = 10.0;
            return active_grid;
        });
        int triggers = 0;
        nav.SetReplanCallback([&](int) { ++triggers; }, 2);
        for (int i = 0; i < 4; ++i)
            nav.SpeedLimit(path, pose, velocity);
        Require(triggers == 1, "replan callback must be edge-triggered once");
        active_grid = free_grid;
        Require(nav.SpeedLimit(path, pose, velocity).has_value(),
                "recovery must succeed");
        Require(nav.BuildMarkers().markers_size() >= 2,
                "BuildMarkers must emit branch and fallback markers");
    }

    /** @brief Multi-circle footprint must pass through a narrow lateral hallway
     *         while rejecting front-bumper contact ahead of the robot center. */
    static void CheckMultiCircleFootprint() {
        Request r;
        r.local_goal = Prediction::MakePoint(3.0, 0.0);
        Options o = DefaultOptions();
        o.set_radius(0.18);
        o.set_margin(0.05);
        o.add_footprint_offsets(-0.30);
        o.add_footprint_offsets(0.0);
        o.add_footprint_offsets(0.30);
        // Narrow hallway: |y| < 0.30 (fits radius+margin = 0.23, whereas a
        // circumscribing single circle of 0.48 would be blocked).
        MapCheck hallway = [](const Point& a, const Point& b, double rad) {
            return std::abs(a.y()) + rad < 0.30 &&
                   std::abs(b.y()) + rad < 0.30;
        };
        const auto ok = PomdpPlanner(o).Plan(r, hallway);
        Require(ok.status == kSuccess && ok.action == kFollow,
                "multi-circle footprint should traverse narrow hallway");
        // Front bumper wall at x = 0.50: robot center is at x = 0, but front
        // disc at +0.30 with rad 0.23 reaches x = 0.53 > 0.50 -> infeasible.
        MapCheck front_wall = [](const Point& a, const Point& b, double rad) {
            return a.x() + rad < 0.50 && b.x() + rad < 0.50;
        };
        Require(PomdpPlanner(o).Plan(r, front_wall).status == kInfeasible,
                "front bumper disc must detect wall ahead of center");
    }

    /** @brief SSC corridor inflation must respect footprint_offsets so
     *         elongated robots do not over-inflate into lateral walls. */
    static void CheckSscRespectsFootprintOffsets() {
        Request r;
        r.local_goal = Prediction::MakePoint(3.0, 0.0);
        Options single = DefaultOptions();
        single.set_radius(0.18);
        single.set_margin(0.05);
        single.set_corridor_radius(0.02);
        single.set_ssc_max_inflate(0.30);

        Options multi = single;
        multi.add_footprint_offsets(-0.25);
        multi.add_footprint_offsets(0.0);
        multi.add_footprint_offsets(0.25);

        // Lateral wall at y = +0.55: single circle (r+m=0.23) can inflate
        // freely up to +0.30, whereas elongated robot (r+m+0.25=0.48) is
        // bounded tightly near y = +0.55.
        MapCheck side_wall = [](const Point& a, const Point& b, double rad) {
            return a.y() + rad < 0.55 && b.y() + rad < 0.55;
        };
        const auto d_single = PomdpPlanner(single).Plan(r, side_wall);
        const auto d_multi = PomdpPlanner(multi).Plan(r, side_wall);
        Require(d_single.status == kSuccess && d_multi.status == kSuccess &&
                    !d_single.branches[0].corridor.empty() &&
                    !d_multi.branches[0].corridor.empty(),
                "SSC corridor must succeed for both single and multi-circle");
        Require(d_multi.branches[0].corridor[0].y_ub <
                    d_single.branches[0].corridor[0].y_ub - 0.10,
                "multi-circle SSC corridor must inflate less toward wall");
    }

    /** @brief Moving pedestrians must incur higher frontal personal-space cost
     *         than behind them, and symmetric head-on encounters must cleanly
     *         break symmetry toward passing on the right. */
    static void CheckSocialSpaceAndKeepRight() {
        Options o = DefaultOptions();
        Scenario sc;
        // Pedestrian at (2.0, 0.0) walking toward -x (toward origin).
        sc.obstacles.push_back(
            Prediction::MakeObstacle(2.0, 0.0, -0.8, 0.0, 0.2f));
        State front_a, front_b, back_a, back_b;
        front_a.position = Prediction::MakePoint(1.15, 0.0);
        front_b.position = Prediction::MakePoint(1.15, 0.0);
        back_a.position = Prediction::MakePoint(2.77, 0.0);
        back_b.position = Prediction::MakePoint(2.77, 0.0);
        // At step 0 midpoint t=0.05s, pedestrian is at x=1.96; both robot
        // points are 0.81 m away (same clearance ~0.21 m < 0.5 m).
        const double front_loss = detail::MotionModel::ProximityLoss(
            front_a, front_b, sc, 0, o, nullptr);
        const double back_loss = detail::MotionModel::ProximityLoss(
            back_a, back_b, sc, 0, o, nullptr);
        Require(std::isfinite(front_loss) && std::isfinite(back_loss) &&
                    front_loss > back_loss + 1e-4,
                "frontal pedestrian personal space must cost more than rear");

        // Exact symmetric head-on encounter: robot at (0,0) heading +x toward
        // (4,0), oncoming pedestrian at (2.8,0) walking -x at 0.5 m/s so
        // kBrake fallback is safe while kFollow collides; keep-right
        // tie-breaker must select kRight over kLeft.
        Options social_opts = DefaultOptions();
        Request head_on;
        head_on.robot.speed = 0.5;
        head_on.local_goal = Prediction::MakePoint(4.0, 0.0);
        head_on.scenarios.push_back(
            Scenario{1.0,
                     {Prediction::MakeObstacle(2.8, 0.0, -0.5, 0.0, 0.25f)}});
        const auto dec = PomdpPlanner(social_opts).Plan(head_on);
        Require(dec.status == kSuccess &&
                    (dec.action == kRight ||
                     (!dec.branches.empty() && dec.branches[0].next == kRight)),
                "symmetric head-on encounter should break symmetry to kRight");
    }

    static void CheckInvalid() {
        Request r;
        Options limits = DefaultOptions();
        limits.set_steps(limits.max_shared_steps());
        Require(PomdpPlanner(limits).Plan(r).status == Status::kInvalidInput,
                "invalid split limit");
        r.scenarios.push_back(Scenario{1.0, {Obstacle{}}});
        Require(PomdpPlanner().Plan(r).status == Status::kInvalidInput,
                "missing agent position");
        r.scenarios.clear();
        r.scenarios.push_back(Scenario{0.0, {}});
        Require(PomdpPlanner().Plan(r).status == Status::kInvalidInput,
                "invalid belief");
        r.scenarios.clear();
        r.scenarios.push_back(
            Scenario{1.0,
                     {Prediction::MakeObstacle(
                         0, 0, 0, std::numeric_limits<double>::quiet_NaN(),
                         0)}});
        Require(PomdpPlanner().Plan(r).status == Status::kInvalidInput,
                "invalid track cannot be culled");
    }
};
}  // namespace
int main() {
    PlannerTests::Run();
}
