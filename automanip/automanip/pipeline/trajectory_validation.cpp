// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/trajectory_validation.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_set>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/dynamics/dynamics_solver.hpp"
#include "automanip/motion/scene/planning_scene.hpp"
#include "automanip/pipeline/time_parameterization.hpp"

namespace automanip {
namespace trajectory {
namespace {

// A duration encoded as integral nanoseconds may differ by one tick.
bool WithinRate(double delta, double rate, double dt) {
  return std::isfinite(delta) && std::abs(delta) <= rate * (dt + 1e-9) + 1e-8;
}

// Maximum integral of a signal bounded by cap and by its slope, with
// specified boundary values. The extremal profile ramps up, coasts if
// necessary, then ramps down. Reflect both endpoints for the lower bound.
bool Reachable(double displacement, double start, double end, double dt,
               double cap, double slope) {
  if (!WithinRate(end - start, slope, dt)) return false;
  const auto maximum = [&](double a, double b) {
    if (slope * dt >= (cap - a) + (cap - b)) {
      return cap * dt -
             ((cap - a) * (cap - a) + (cap - b) * (cap - b)) / (2 * slope);
    }
    return 0.5 * (a + b) * dt +
           0.25 * (slope * dt * dt - (b - a) * (b - a) / slope);
  };
  const double tolerance = 1e-8 + cap * 1e-9;
  return displacement <= maximum(start, end) + tolerance &&
         -displacement <= maximum(-start, -end) + tolerance;
}

}  // namespace

bool ValidateTimedTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    const planner::MotionPlanRequest* request, std::string* error) {
  if (error) error->clear();
  auto fail = [&](const std::string& reason) {
    if (error) *error = reason;
    return false;
  };
  const int n = path.joint_names_size();
  if (!n || !path.points_size()) return fail("Empty trajectory");
  std::unordered_set<std::string> names;
  for (const auto& name : path.joint_names()) {
    if (name.empty() || !names.insert(name).second)
      return fail("Empty or duplicate trajectory joint " + name);
  }
  TimeParameterizationOptions limits;
  if (request) {
    if (request->model && !request->pb.group().empty()) {
      const auto expected = request->model->GetJointNames(request->pb.group());
      if (!std::is_permutation(expected.begin(), expected.end(),
                               path.joint_names().begin(),
                               path.joint_names().end()))
        return fail("Trajectory does not match planning group");
    }
    if (!ResolveTimingOptions(*request, path, &limits))
      return fail("Invalid motion limits or scaling");
  }
  const auto valid = [n](const auto& values) {
    return values.empty() ||
           (values.size() == n &&
            std::all_of(values.begin(), values.end(),
                        [](double x) { return std::isfinite(x); }));
  };
  // MoveIt start_state_max_bounds_error: the recorded FixStartStateBounds
  // prefix is waypoint 0 and may sit just outside the limits by this margin.
  // Every later waypoint, including the repaired planning start, is strict.
  const double start_bounds_margin =
      request && request->start_state_max_bounds_error > 0.0 &&
              std::isfinite(request->start_state_max_bounds_error)
          ? request->start_state_max_bounds_error
          : 0.0;
  double last_time = -1;
  double last_dt = 0;
  for (int i = 0; i < path.points_size(); ++i) {
    const auto& point = path.points(i);
    const auto& stamp = point.time_from_start();
    const double time = GetDurationSeconds(stamp);
    if (stamp.sec() < 0 || stamp.nanosec() < 0 ||
        stamp.nanosec() >= 1000000000 || time <= last_time ||
        point.positions_size() != n || !valid(point.positions()) ||
        !valid(point.velocities()) || !valid(point.accelerations()) ||
        !valid(point.effort()))
      return fail("Invalid time or joint data at waypoint " +
                  std::to_string(i));
    const double dt = time - last_time;
    last_time = time;
    if (!request) continue;
    for (int j = 0; j < n; ++j) {
      const auto& name = path.joint_names(j);
      const auto reject = [&](const char* reason) {
        return fail(name + " at waypoint " + std::to_string(i) + " " + reason);
      };
      const auto* joint =
          request->model ? request->model->GetJointLimits(name) : nullptr;
      const double q = point.positions(j);
      const double bounds_margin = i == 0 ? start_bounds_margin : 0.0;
      if (joint && joint->has_position_limits() &&
          (!std::isfinite(joint->min_position()) ||
           !std::isfinite(joint->max_position()) ||
           q < joint->min_position() - bounds_margin ||
           q > joint->max_position() + bounds_margin))
        return reject("violates position limits");
      const double vmax = limits.max_velocity_vector(j);
      const double amax = limits.max_acceleration_vector(j);
      if (point.velocities_size() &&
          std::abs(point.velocities(j)) > vmax + 1e-8)
        return reject("exceeds velocity limit");
      if (point.accelerations_size() &&
          std::abs(point.accelerations(j)) > amax + 1e-8)
        return reject("exceeds acceleration limit");
      const bool jerk =
          joint && (joint->has_jerk_limits() || joint->max_jerk() != 0);
      if (jerk && path.points_size() > 1 &&
          (!point.velocities_size() || !point.accelerations_size()))
        return reject("missing derivatives for jerk check");
      if (!i) continue;
      const auto& prev = path.points(i - 1);
      const double dq = q - prev.positions(j);
      if (!WithinRate(dq, vmax, dt))
        return reject("exceeds segment speed limit");
      if (point.velocities_size() && prev.velocities_size() &&
          !Reachable(dq, prev.velocities(j), point.velocities(j), dt, vmax,
                     amax))
        return reject(
            "displacement inconsistent with velocity and acceleration limits");
      if (jerk) {
        const double v0 = prev.velocities(j);
        const double v1 = point.velocities(j);
        const double a0 = prev.accelerations(j);
        const double a1 = point.accelerations(j);
        if (!Reachable(v1 - v0, a0, a1, dt, amax, joint->max_jerk()))
          return reject("exceeds segment jerk limit");
        // Integrating jerk against t(T-t)/2 gives the trapezoidal
        // displacement error. Subtracting its median 3T^2/32 bounds the
        // remainder by J*T^3/32, tight for symmetric rest-to-rest moves.
        const double residual =
            dq - 0.5 * (v0 + v1) * dt + (3.0 / 32) * (a1 - a0) * dt * dt;
        if (std::abs(residual) >
            joint->max_jerk() * dt * dt * dt / 32 + 1e-8 + vmax * 1e-9)
          return reject("displacement inconsistent with jerk limit");
      }
      // Consecutive mean velocities are separated by half the sum of
      // their durations. This bound also applies to position-only paths.
      if (i >= 2) {
        const double before =
            prev.positions(j) - path.points(i - 2).positions(j);
        const double tolerance = (1e-9 * vmax + 1e-10) * (1 / dt + 1 / last_dt);
        if (std::abs(dq / dt - before / last_dt) >
            0.5 * amax * (dt + last_dt) + tolerance)
          return reject("exceeds acceleration between edges");
      }
    }
    last_dt = dt;
  }
  return true;
}

namespace {
bool MakeEffortContext(const planner::MotionPlanRequest& request,
                       dynamics::EffortContext& context, std::string* error) {
  if (error) error->clear();
  if (!request.dynamics) {
    if (error) *error = "Inverse dynamics backend unavailable";
    return false;
  }
  context.reference = request.scene ? request.scene->GetCurrentState()
                                    : request.pb.start_state();
  if (request.scene) {
    for (const auto& attachment : request.scene->GetAttachedObjects()) {
      const auto& id = attachment.object().id();
      const auto it = request.payload_inertias.find(id);
      if (id.empty() || it == request.payload_inertias.end()) {
        if (error) *error = "Missing inertia for attached object " + id;
        return false;
      }
      context.payloads.push_back({attachment, it->second});
    }
  }
  return true;
}

bool CheckEffort(const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
                 const planner::MotionPlanRequest& request, std::string* error,
                 double* stretch) {
  dynamics::EffortContext context;
  if (!MakeEffortContext(request, context, error)) return false;
  if (request.dynamics->CheckEffortLimits(path, error, context, stretch))
    return true;
  if (error && error->empty()) *error = "Inverse dynamics check failed";
  return false;
}

}  // namespace

bool ApplyBiasTorques(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                      const planner::MotionPlanRequest& request,
                      std::string* error) {
  dynamics::EffortContext context;
  if (!MakeEffortContext(request, context, error)) return false;
  if (path && request.dynamics->ApplyBiasTorques(path, context)) return true;
  if (error)
    *error = "Cannot compute bias for the supplied joint state and load";
  return false;
}

bool ApplyInverseDynamics(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                          const planner::MotionPlanRequest& request,
                          std::string* error) {
  dynamics::EffortContext context;
  if (!MakeEffortContext(request, context, error)) return false;
  if (path && request.dynamics->ApplyInverseDynamics(path, context)) return true;
  if (error) *error = "Cannot generate inverse dynamics feedforward";
  return false;
}

bool ValidateEffortLimits(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    const planner::MotionPlanRequest& request, std::string* error) {
  double unused = 1;
  return CheckEffort(path, request, error,
                     request.retime_for_effort_limits ? &unused : nullptr);
}

bool ApplyEffortLimits(automsgs::msgs::trajectory_msgs::JointTrajectory* path,
                       const planner::MotionPlanRequest& request,
                       std::string* error) {
  if (!path || !path->points_size()) {
    if (error) *error = "Empty trajectory for effort check";
    return false;
  }
  if (!request.retime_for_effort_limits)
    return ValidateEffortLimits(*path, request, error);
  double scale = 1;
  if (CheckEffort(*path, request, error, &scale)) return true;
  if (!std::isfinite(scale) || scale <= 1 || path->points_size() < 2)
    return false;
  // Do not alter commanded endpoint motion or invalidate explicit feedforward.
  const auto at_rest = [](const auto& point) {
    for (double v : point.velocities())
      if (std::abs(v) > 1e-9) return false;
    for (double a : point.accelerations())
      if (std::abs(a) > 1e-9) return false;
    return true;
  };
  const auto reject = [&](const char* reason) {
    if (error) *error = reason;
    return false;
  };
  if (!at_rest(path->points(0)) ||
      !at_rest(path->points(path->points_size() - 1)))
    return reject("Effort retiming requires stationary endpoints");
  scale *= 1 + 1e-8;
  auto candidate = *path;
  for (auto& point : *candidate.mutable_points()) {
    const double time = GetDurationSeconds(point.time_from_start()) * scale;
    if (point.effort_size())
      return reject("Cannot retime explicit effort commands");
    if (!std::isfinite(time) || time < 0 ||
        time > std::numeric_limits<int32_t>::max())
      return reject("Effort retiming exceeds duration range");
    SetDurationSeconds(time, point.mutable_time_from_start());
    for (auto& v : *point.mutable_velocities()) v /= scale;
    for (auto& a : *point.mutable_accelerations()) a /= scale * scale;
  }
  if (!ValidateTimedTrajectory(candidate, &request, error) ||
      !ValidateEffortLimits(candidate, request, error))
    return false;
  path->Swap(&candidate);
  return true;
}

}  // namespace trajectory
}  // namespace automanip
