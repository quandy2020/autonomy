/*
 * Copyright 2026 The Openbot Authors
 *
 * Kunz–Stilman time-optimal trajectory generation with PathSegment curvature (linear + circular blends).
 */

#include "automanip/pipeline/time_parameterization.hpp"

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <vector>

#include "automanip/pipeline/kunz_stilman_path.hpp"

namespace automanip {
namespace trajectory {
namespace {

double JointMaximumVelocity(const TimeParameterizationOptions& options, std::size_t j) {
  if (static_cast<int>(j) < options.max_velocity_vector_size() &&
      options.max_velocity_vector(static_cast<int>(j)) > 0.0) {
    return options.max_velocity_vector(static_cast<int>(j));
  }
  return std::max(1e-6, options.max_velocity());
}

double JointMaximumAcceleration(const TimeParameterizationOptions& options, std::size_t j) {
  if (static_cast<int>(j) < options.max_acceleration_vector_size() &&
      options.max_acceleration_vector(static_cast<int>(j)) > 0.0) {
    return options.max_acceleration_vector(static_cast<int>(j));
  }
  return std::max(1e-6, options.max_acceleration());
}

bool WriteTimes(automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
                const std::vector<double>& times) {
  if (times.size() != static_cast<std::size_t>(trajectory->points_size()))
    return false;
  for (double t : times) {
    if (!std::isfinite(t) || t < 0 || t > std::numeric_limits<int32_t>::max())
      return false;
  }
  for (int i = 0; i < trajectory->points_size(); ++i)
    SetDurationSeconds(
        times[i], trajectory->mutable_points(i)->mutable_time_from_start());
  return true;
}

// Conservative rest-to-rest timing if path integration fails. Synchronize
// each edge to the slowest joint's triangular or trapezoidal profile.
bool ApplyStopToStopTiming(
    automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
    const TimeParameterizationOptions& options) {
  std::vector<double> times(trajectory->points_size(), 0);
  for (int i = 1; i < trajectory->points_size(); ++i) {
    const auto& a = trajectory->points(i - 1);
    const auto& b = trajectory->points(i);
    double duration = 0;
    for (int j = 0; j < a.positions_size(); ++j) {
      const double d = std::abs(b.positions(j) - a.positions(j));
      const double speed = JointMaximumVelocity(options, j);
      const double accel = JointMaximumAcceleration(options, j);
      const double minimum = d <= speed * speed / accel
                                 ? 2 * std::sqrt(d / accel)
                                 : d / speed + speed / accel;
      duration = std::max(duration, minimum);
    }
    times[i] = times[i - 1] + duration;
  }
  if (!WriteTimes(trajectory, times)) return false;
  for (auto& point : *trajectory->mutable_points()) {
    point.clear_velocities();
    point.clear_accelerations();
    for (int j = 0; j < point.positions_size(); ++j) {
      point.add_velocities(0);
      point.add_accelerations(0);
    }
  }
  return true;
}

/**
 * Discrete Kunz parameterization on a blended Path:
 * sample s, apply velocity/acceleration limits with curvature, forward/backward integrate.
 */
bool ApplyTimeOptimalTrajectoryGenerationAlongPath(automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
                          const TimeParameterizationOptions& options) {
  const std::size_t n_wp = static_cast<std::size_t>(trajectory->points_size());
  const std::size_t dof =
      static_cast<std::size_t>(trajectory->points(0).positions_size());
  std::vector<kunz::JointConfiguration> waypoints(n_wp);
  for (std::size_t i = 0; i < n_wp; ++i) {
    const auto& pt = trajectory->points(static_cast<int>(i));
    waypoints[i].assign(pt.positions().begin(), pt.positions().end());
    waypoints[i].resize(dof, 0.0);
  }

  const double max_dev =
      options.path_tolerance() > 0.0 ? options.path_tolerance() : 0.1;
  kunz::Path path = kunz::Path::Create(waypoints, max_dev);
  if (!std::isfinite(path.GetLength()) || path.GetLength() < 1e-12) return false;

  std::vector<double> max_velocities(dof), max_accelerations(dof);
  for (std::size_t j = 0; j < dof; ++j) {
    max_velocities[j] = JointMaximumVelocity(options, j);
    max_accelerations[j] = JointMaximumAcceleration(options, j);
  }

  const auto& wp_s = path.WaypointPositions();
  // Prefer continuous Kunz switching-point integration.
  std::vector<kunz::Trajectory::Step> steps;
  const double dt = options.integration_time_step() > 0.0
                        ? options.integration_time_step()
                        : 0.001;
  if (kunz::Trajectory::Create(path, max_velocities, max_accelerations, dt, &steps) &&
      steps.size() >= 2) {
    std::vector<double> times(n_wp, 0.0);
    for (std::size_t i = 0; i < n_wp; ++i) {
      times[i] = kunz::Trajectory::TimeAtPathPos(steps, wp_s[i]);
    }
    return WriteTimes(trajectory, times);
  }

  // Discrete fallback (same curvature limits).
  constexpr double kDs = 0.01;
  if (path.GetLength() / kDs > 1000000) return false;
  std::vector<double> s_samples;
  s_samples.push_back(0.0);
  for (double s = kDs; s < path.GetLength(); s += kDs) {
    s_samples.push_back(s);
  }
  for (const auto& sp : path.SwitchingPoints()) {
    s_samples.push_back(sp.first);
  }
  s_samples.push_back(path.GetLength());
  std::sort(s_samples.begin(), s_samples.end());
  s_samples.erase(std::unique(s_samples.begin(), s_samples.end(),
                              [](double a, double b) {
                                return std::abs(a - b) < 1e-9;
                              }),
                  s_samples.end());

  const std::size_t n = s_samples.size();
  std::vector<double> v_lim(n, 0.0);
  std::vector<double> a_fwd_cap(n, options.max_acceleration());
  for (std::size_t i = 0; i < n; ++i) {
    const double s = s_samples[i];
    const kunz::JointConfiguration tang = path.GetTangent(s);
    const kunz::JointConfiguration curv = path.GetCurvature(s);
    const double vv = kunz::VelocityMaxPathVelocity(tang, max_velocities);
    const double va = kunz::AccelerationMaxPathVelocity(tang, curv, max_accelerations);
    v_lim[i] = std::min(vv, va);
    if (!std::isfinite(v_lim[i])) {
      v_lim[i] = vv;
    }
  }
  v_lim.front() = 0.0;
  v_lim.back() = 0.0;

  // Forward: v²[i+1] ≤ v²[i] + 2 a_path ds  with curvature-aware a_path.
  std::vector<double> v_fwd(n, 0.0);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double ds = s_samples[i + 1] - s_samples[i];
    if (ds < 1e-12) {
      v_fwd[i + 1] = std::min(v_lim[i + 1], v_fwd[i]);
      continue;
    }
    const double s_mid = 0.5 * (s_samples[i] + s_samples[i + 1]);
    const kunz::JointConfiguration tang = path.GetTangent(s_mid);
    const kunz::JointConfiguration curv = path.GetCurvature(s_mid);
    double a_path = kunz::MinMaxPathAcceleration(tang, curv, v_fwd[i], max_accelerations,
                                                 true);
    if (!std::isfinite(a_path) || a_path < 1e-9) {
      a_path = options.max_acceleration();
    }
    const double v2 = v_fwd[i] * v_fwd[i] + 2.0 * a_path * ds;
    v_fwd[i + 1] = std::min(v_lim[i + 1], std::sqrt(std::max(0.0, v2)));
  }

  std::vector<double> v_bwd(n, 0.0);
  for (std::size_t k = n - 1; k > 0; --k) {
    const std::size_t i = k - 1;
    const double ds = s_samples[i + 1] - s_samples[i];
    if (ds < 1e-12) {
      v_bwd[i] = std::min(v_lim[i], v_bwd[i + 1]);
      continue;
    }
    const double s_mid = 0.5 * (s_samples[i] + s_samples[i + 1]);
    const kunz::JointConfiguration tang = path.GetTangent(s_mid);
    const kunz::JointConfiguration curv = path.GetCurvature(s_mid);
    double a_path = std::abs(
        kunz::MinMaxPathAcceleration(tang, curv, v_bwd[i + 1], max_accelerations, false));
    if (!std::isfinite(a_path) || a_path < 1e-9) {
      a_path = options.max_acceleration();
    }
    const double v2 = v_bwd[i + 1] * v_bwd[i + 1] + 2.0 * a_path * ds;
    v_bwd[i] = std::min(v_lim[i], std::sqrt(std::max(0.0, v2)));
  }

  std::vector<double> v(n);
  for (std::size_t i = 0; i < n; ++i) {
    v[i] = std::min({v_lim[i], v_fwd[i], v_bwd[i]});
  }

  // Build time(s) from samples.
  std::vector<double> t_s(n, 0.0);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double ds = s_samples[i + 1] - s_samples[i];
    const double v_avg = 0.5 * (v[i] + v[i + 1]);
    if (ds < 1e-12) {
      t_s[i + 1] = t_s[i];
      continue;
    }
    if (v_avg < 1e-9) {
      return ApplyStopToStopTiming(trajectory, options);
    }
    t_s[i + 1] = t_s[i] + ds / v_avg;
  }

  auto time_at_s = [&](double s_query) {
    if (s_query <= s_samples.front()) {
      return 0.0;
    }
    if (s_query >= s_samples.back()) {
      return t_s.back();
    }
    const auto next = std::lower_bound(s_samples.begin(), s_samples.end(), s_query);
    const std::size_t i = next - s_samples.begin() - 1;
    const double u = (s_query - s_samples[i]) /
                     std::max(1e-12, s_samples[i + 1] - s_samples[i]);
    return t_s[i] + u * (t_s[i + 1] - t_s[i]);
  };

  std::vector<double> times(n_wp, 0.0);
  for (std::size_t i = 0; i < n_wp; ++i) {
    times[i] = time_at_s(wp_s[i]);
  }
  return WriteTimes(trajectory, times);
}

}  // namespace

bool ResolveTimingOptions(
    const planner::MotionPlanRequest& request,
    const automsgs::msgs::trajectory_msgs::JointTrajectory& path,
    TimeParameterizationOptions* options) {
  const auto& pb = request.pb;
  const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
  if (!options || path.joint_names_size() == 0 || path.points_size() == 0 ||
      path.points(0).positions_size() != path.joint_names_size() ||
      !std::isfinite(pb.blend_radius()) || pb.blend_radius() < 0 ||
      !positive(pb.max_velocity()) || !positive(pb.max_acceleration()) ||
      !positive(pb.velocity_scale()) || pb.velocity_scale() > 1.0 ||
      !positive(pb.acceleration_scale()) || pb.acceleration_scale() > 1.0) {
    return false;
  }

  TimeParameterizationOptions resolved;
  resolved.set_max_velocity(pb.max_velocity() * pb.velocity_scale());
  resolved.set_max_acceleration(pb.max_acceleration() * pb.acceleration_scale());
  resolved.set_path_tolerance(std::max(1e-3, pb.blend_radius()));
  std::unordered_set<std::string> names;
  bool jerk_required = false;
  for (const auto& name : path.joint_names()) {
    if (name.empty() || !names.insert(name).second) return false;
    const auto* limits = request.model ? request.model->GetJointLimits(name)
                                       : nullptr;
    double velocity = pb.max_velocity();
    double acceleration = pb.max_acceleration();
    if (limits) {
      if (limits->has_velocity_limits() || limits->max_velocity() != 0) {
        if (!positive(limits->max_velocity())) return false;
        velocity = std::min(velocity, limits->max_velocity());
      }
      if (limits->has_acceleration_limits() || limits->max_acceleration() != 0) {
        if (!positive(limits->max_acceleration())) return false;
        acceleration = std::min(acceleration, limits->max_acceleration());
      }
    }
    velocity *= pb.velocity_scale();
    acceleration *= pb.acceleration_scale();
    // Kunz clamps smaller values internally. Refuse to exceed a requested cap.
    if (!positive(velocity) || !positive(acceleration) || velocity < 1e-6 ||
        acceleration < 1e-6) return false;
    resolved.add_max_velocity_vector(velocity);
    resolved.add_max_acceleration_vector(acceleration);
    const bool has_jerk = limits && (limits->has_jerk_limits() ||
                                     limits->max_jerk() != 0);
    const double jerk = has_jerk ? limits->max_jerk() : 10.0 * acceleration;
    if (!positive(jerk)) return false;
    resolved.add_max_jerk_vector(jerk);
    jerk_required |= has_jerk;
  }
  if (!jerk_required) resolved.clear_max_jerk_vector();
  options->Swap(&resolved);
  return true;
}

bool ApplyTimeOptimalTrajectoryGeneration(
    automsgs::msgs::trajectory_msgs::JointTrajectory* trajectory,
    const TimeParameterizationOptions& options) {
  if (!trajectory || trajectory->points_size() == 0 ||
      trajectory->points(0).positions_size() == 0) {
    return false;
  }

  const int dof = trajectory->points(0).positions_size();
  for (const auto& point : trajectory->points()) {
    if (point.positions_size() != dof ||
        !std::all_of(point.positions().begin(), point.positions().end(),
                     [](double position) { return std::isfinite(position); })) {
      return false;
    }
  }
  const auto valid_limits = [dof](const auto& values) {
    return (values.empty() || values.size() == dof) &&
           std::all_of(values.begin(), values.end(),
                       [](double x) { return std::isfinite(x) && x >= 1e-6; });
  };
  if ((trajectory->joint_names_size() &&
       trajectory->joint_names_size() != dof) ||
      !valid_limits(options.max_velocity_vector()) ||
      !valid_limits(options.max_acceleration_vector()) ||
      !std::isfinite(options.max_velocity()) || options.max_velocity() < 0 ||
      !std::isfinite(options.max_acceleration()) ||
      options.max_acceleration() < 0 ||
      !std::isfinite(options.path_tolerance()) ||
      options.path_tolerance() < 0 ||
      !std::isfinite(options.integration_time_step()) ||
      options.integration_time_step() < 0 ||
      !std::isfinite(options.min_joint_change()) ||
      options.min_joint_change() < 0)
    return false;
  const double min_change =
      options.min_joint_change() > 0 ? options.min_joint_change() : 0.001;
  TimeParameterizationOptions resolved_options = options;
  if (resolved_options.path_tolerance() <= 0.0) {
    resolved_options.set_path_tolerance(0.1);
  }
  if (resolved_options.integration_time_step() <= 0.0) {
    resolved_options.set_integration_time_step(0.001);
  }

  automsgs::msgs::trajectory_msgs::JointTrajectory compact;
  // Collapse near-duplicate consecutive waypoints (zero-length edges break
  // time-optimal generation).
  {
    *compact.mutable_header() = trajectory->header();
    *compact.mutable_joint_names() = trajectory->joint_names();
    *compact.add_points() = trajectory->points(0);
    for (int i = 1; i < trajectory->points_size(); ++i) {
      const auto& a = compact.points(compact.points_size() - 1);
      const auto& b = trajectory->points(i);
      bool distinct = false;
      for (int j = 0; j < dof; ++j) {
        if (std::abs(a.positions(j) - b.positions(j)) > min_change) {
          distinct = true;
          break;
        }
      }
      // Filtering must never turn a small but nonzero command into a hold.
      if (!distinct && i + 1 == trajectory->points_size() &&
          compact.points_size() == 1) {
        distinct = !std::equal(a.positions().begin(), a.positions().end(),
                               b.positions().begin());
      }
      if (distinct) {
        *compact.add_points() = b;
      } else if (i == trajectory->points_size() - 1 &&
                 compact.points_size() > 1) {
        // Preserve the exact goal and its metadata on a nonstationary path.
        *compact.mutable_points(compact.points_size() - 1) = b;
      }
    }
    if (compact.points_size() < 2) {
      auto* hold = compact.mutable_points(0);
      hold->clear_time_from_start();
      hold->clear_velocities();
      hold->clear_accelerations();
      for (int j = 0; j < dof; ++j) {
        hold->add_velocities(0);
        hold->add_accelerations(0);
      }
      trajectory->Swap(&compact);
      return true;
    }
  }
  if ((!options.max_velocity_vector_size() && options.max_velocity() < 1e-6) ||
      (!options.max_acceleration_vector_size() &&
       options.max_acceleration() < 1e-6))
    return false;
  // Derivatives from the input time grid cannot describe the retimed path.
  // Leave interior derivatives unspecified for the Ruckig boundary estimator.
  for (auto& point : *compact.mutable_points()) {
    point.clear_velocities();
    point.clear_accelerations();
  }
  bool ok = compact.points_size() == 2
                ? ApplyStopToStopTiming(&compact, resolved_options)
                : ApplyTimeOptimalTrajectoryGenerationAlongPath(
                      &compact, resolved_options);
  if (!ok) {
    ok = ApplyStopToStopTiming(&compact, resolved_options);
  }
  if (!ok) {
    return false;
  }
  // Enforce joint speed bounds even on blended corners and fallback paths.
  std::vector<double> times(static_cast<std::size_t>(compact.points_size()),
                            0.0);
  for (int i = 0; i < compact.points_size(); ++i) {
    times[static_cast<std::size_t>(i)] =
        GetTrajectoryPointTimeSeconds(compact, i);
  }
  double previous = times.front();
  times.front() = 0.0;
  for (std::size_t i = 1; i < times.size(); ++i) {
    if (!std::isfinite(times[i])) return false;
    double duration = std::max(1e-6, times[i] - previous);
    previous = times[i];
    const auto& a = compact.points(static_cast<int>(i - 1));
    const auto& b = compact.points(static_cast<int>(i));
    for (int j = 0; j < a.positions_size(); ++j) {
      const double distance = std::abs(b.positions(j) - a.positions(j));
      duration = std::max(duration,
                          distance / JointMaximumVelocity(resolved_options, j));
    }
    times[i] = times[i - 1] + duration;
    if (times[i] > std::numeric_limits<int32_t>::max()) return false;
  }
  // Blended path times are mapped back onto the original joint vertices.
  // One common stretch preserves synchronization and scales acceleration
  // quadratically, including at reversals and the two rest boundaries.
  double stretch = 1;
  for (int j = 0; j < dof; ++j) {
    const double limit = JointMaximumAcceleration(resolved_options, j);
    double previous_speed = 0;
    double previous_dt = 0;
    for (int i = 1; i < compact.points_size(); ++i) {
      const double dt = times[i] - times[i - 1];
      if (!(dt > 0)) return false;
      const double speed = (compact.points(i).positions(j) -
                            compact.points(i - 1).positions(j)) /
                           dt;
      const double accel =
          2 * std::abs(speed - previous_speed) / (dt + previous_dt);
      stretch = std::max(stretch, std::sqrt(accel / limit));
      previous_speed = speed;
      previous_dt = dt;
    }
    stretch = std::max(stretch, std::sqrt(2 * std::abs(previous_speed) /
                                          (previous_dt * limit)));
  }
  for (double& time : times) time *= stretch;
  if (!WriteTimes(&compact, times)) return false;
  trajectory->Swap(&compact);
  return true;
}

}  // namespace trajectory
}  // namespace automanip
