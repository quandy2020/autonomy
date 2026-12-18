// Copyright 2026 The Openbot Authors
#include "automanip/pipeline/trajectory_validation.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_set>

#include "automanip/model/joint_state_utilities.hpp"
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
      if (joint && joint->has_position_limits() &&
          (!std::isfinite(joint->min_position()) ||
           !std::isfinite(joint->max_position()) || q < joint->min_position() ||
           q > joint->max_position()))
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

}  // namespace trajectory
}  // namespace automanip
