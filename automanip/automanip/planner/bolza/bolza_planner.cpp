// Copyright 2026 The Openbot Authors
#ifdef AUTOMANIP_HAS_BOLZA

#include <algorithm>
#include <bolza/core/penalties/penalties/squared_hinge_penalty.hpp>
#include <bolza/core/soft_constraint/state_input_soft_box_constraint.hpp>
#include <bolza/solver.hpp>
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/common/planner_interface.hpp"
#include "automanip/constraints/constraint_samplers.hpp"
#include "automanip/model/continuous_joint_path.hpp"
#include "automanip/model/error_codes.hpp"
#include "automanip/motion/scene/planning_scene.hpp"
#include "automanip/pipeline/time_parameterization.hpp"

namespace automanip {
namespace planner {

// Joint-space double integrator. SLQ generates geometry, then the normal
// pipeline applies the robot's timing, smoothing and validation policies.
class BolzaPlanner final : public common::PlannerInterface {
 public:
  bool Init(const std::string&) override { return true; }

  proto::MotionPlanResponse Plan(const MotionPlanRequest& request) override {
    using Clock = std::chrono::steady_clock;
    const auto started = Clock::now();
    const auto& pb = request.pb;
    const auto& start = pb.start_state();
    auto goal = pb.goal_state();
    const int n = start.position_size();
    auto fail = [](ErrorCode code, const std::string& message) {
      proto::MotionPlanResponse result;
      result.set_error_code(code);
      result.set_error(message);
      return result;
    };
    if (n == 0 || start.name_size() != n ||
        !model::PrepareJointGoal(request.model.get(), start, &goal))
      return fail(ErrorCode::INVALID_ROBOT_STATE,
                  "Invalid Bolza joint endpoints");
    if (pb.sequence_size() || pb.cartesian_waypoints_size() ||
        pb.has_goal_pose() || !std::isfinite(pb.goal_joint_tolerance()) ||
        pb.goal_joint_tolerance() < 0 || !std::isfinite(pb.planning_time()) ||
        pb.planning_time() < 0)
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Bolza requires a single joint goal");
    const double budget = pb.planning_time() > 0 ? pb.planning_time() : 5;
    const auto expired = [&] {
      return std::chrono::duration<double>(Clock::now() - started).count() >=
             budget;
    };
    proto::MotionPlanResponse result;
    auto* path = result.mutable_trajectory();
    auto q = start;
    q.clear_velocity();
    q.clear_effort();
    AddTrajectoryPoint(path, q, 0);
    trajectory::TimeParameterizationOptions limits;
    if (!trajectory::ResolveTimingOptions(request, *path, &limits))
      return fail(ErrorCode::INVALID_MOTION_PLAN, "Invalid Bolza joint limits");
    using bolza::matrix_t;
    using bolza::vector_t;
    const int nx = 2 * n;
    vector_t initial = vector_t::Zero(nx);
    vector_t target = vector_t::Zero(nx);
    matrix_t A = matrix_t::Zero(nx, nx);
    matrix_t B = matrix_t::Zero(nx, n);
    A.topRightCorner(n, n).setIdentity();
    B.bottomRows(n).setIdentity();
    matrix_t Q = matrix_t::Identity(nx, nx);
    matrix_t R = matrix_t::Zero(n, n);
    using BoxCost = bolza::StateInputSoftBoxConstraint;
    using Penalty = bolza::SquaredHingePenalty;
    std::vector<BoxCost::BoxConstraint> states_box, inputs_box;
    const auto bound = [](int index, double lower, double upper) {
      BoxCost::BoxConstraint box;
      box.index = index;
      box.lowerBound = lower;
      box.upperBound = upper;
      box.penaltyPtr = std::make_unique<Penalty>(Penalty::Config(100.0, 0.0));
      return box;
    };
    // A rest-to-rest cubic has peaks 1.5 |dq|/T and 6 |dq|/T².
    // Scale derivatives to solver time tau=t/T, keeping the SLQ grid fixed.
    double horizon = 1.0;
    for (int j = 0; j < n; ++j) {
      const double travel = std::abs(goal.position(j) - start.position(j));
      horizon =
          std::max({horizon, 1.5 * travel / limits.max_velocity_vector(j),
                    std::sqrt(6 * travel / limits.max_acceleration_vector(j))});
      const auto* joint = request.model
                              ? request.model->GetJointLimits(start.name(j))
                              : nullptr;
      if (joint && joint->has_position_limits()) {
        const double lo = joint->min_position(), hi = joint->max_position();
        if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi ||
            start.position(j) < lo || start.position(j) > hi)
          return fail(ErrorCode::INVALID_ROBOT_STATE,
                      "Invalid Bolza start or position bounds");
        if (goal.position(j) < lo || goal.position(j) > hi)
          return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                      "Bolza goal violates position bounds");
        states_box.push_back(bound(j, lo, hi));
      }
    }
    for (int j = 0; j < n; ++j) {
      initial[j] = start.position(j);
      target[j] = goal.position(j);
      const double v = limits.max_velocity_vector(j) * horizon;
      const double a = limits.max_acceleration_vector(j) * horizon * horizon;
      if (!std::isfinite(v * v) || !std::isfinite(a * a) || v * v == 0 ||
          a * a == 0)
        return fail(ErrorCode::INVALID_MOTION_PLAN,
                    "Invalid scaled Bolza limits");
      states_box.push_back(bound(n + j, -v, v));
      inputs_box.push_back(bound(j, -a, a));
      Q(n + j, n + j) = 0.05 / (v * v);
      R(j, j) = 0.01 / (a * a);
    }
    bolza::Solver::Summary solution;
    try {
      bolza::Problem problem;
      problem.SetLinearDynamics(A, B);
      problem.AddQuadraticCost(Q, R);
      problem.AddCost("joint_limits",
                      std::make_unique<BoxCost>(std::move(states_box),
                                                std::move(inputs_box)));
      problem.AddQuadraticFinalCost(1e4 * matrix_t::Identity(nx, nx));
      problem.SetInitialState(initial);
      problem.SetTarget(target);
      bolza::Solver::Options options;
      options.tf = 1;
      bolza::Solve(options, &problem, &solution);
    } catch (const std::exception& e) {
      return fail(ErrorCode::PLANNING_FAILED, e.what());
    }
    if (expired())
      return fail(ErrorCode::TIMED_OUT, "Bolza solve exceeded deadline");
    const auto& states = solution.state_trajectory;
    const auto& times = solution.time_trajectory;
    if (!solution.ok || states.size() < 2 || states.size() != times.size() ||
        states.size() > 100000)
      return fail(ErrorCode::PLANNING_FAILED,
                  "Invalid Bolza rollout " + solution.message);
    const double tolerance =
        pb.goal_joint_tolerance() > 0 ? pb.goal_joint_tolerance() : 1e-3;
    for (std::size_t i = 0; i < states.size(); ++i) {
      const auto& x = states[i];
      if (x.size() != nx || !x.allFinite() || !std::isfinite(times[i]) ||
          (i && times[i] <= times[i - 1]))
        return fail(ErrorCode::INVALID_MOTION_PLAN, "Malformed Bolza sample");
      if (!i) {
        if (!x.isApprox(initial, 1e-7))
          return fail(ErrorCode::INVALID_ROBOT_STATE, "Bolza start mismatch");
        continue;
      }
      if (i + 1 == states.size() &&
          (x.head(n) - target.head(n)).cwiseAbs().maxCoeff() > tolerance)
        return fail(ErrorCode::PLANNING_FAILED,
                    "Bolza terminal position outside tolerance");
      for (int j = 0; j < n; ++j)
        q.set_position(j, i + 1 == states.size() ? target[j] : x[j]);
      AddTrajectoryPoint(path, q, times[i]);
    }
    limits.set_min_joint_change(1e-8);
    if (!trajectory::ApplyTimeOptimalTrajectoryGeneration(path, limits) ||
        !constraints::SatisfiesPathConstraints(request, *path) ||
        (request.scene && !request.scene->IsPathValidDense(*path, 4)))
      return fail(ErrorCode::INVALID_MOTION_PLAN,
                  "Bolza trajectory failed validation");
    if (expired())
      return fail(ErrorCode::TIMED_OUT, "Bolza validation exceeded deadline");
    result.set_success(true);
    result.set_error_code(ErrorCode::SUCCESS);
    return result;
  }
};

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(BolzaPlanner, common::PlannerInterface);

}  // namespace planner
}  // namespace automanip
#endif  // AUTOMANIP_HAS_BOLZA
