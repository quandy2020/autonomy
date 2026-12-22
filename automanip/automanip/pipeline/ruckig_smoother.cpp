// Copyright 2026 The Openbot Authors

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/pipeline/time_parameterization.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

#ifdef AUTOMANIP_HAS_RUCKIG
#include <ruckig/ruckig.hpp>
#endif

namespace automanip {
namespace trajectory {
namespace {
using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;

#ifdef AUTOMANIP_HAS_RUCKIG
constexpr double kPeriod = 0.01;
constexpr int kMaxSamples = 100000;

bool Positive(double value) { return std::isfinite(value) && value > 0; }

// Keep a common boundary velocity on monotone runs. Stop at reversals.
double BoundaryVelocity(const Path& path, int i, int j,
                        const ruckig::InputParameter<ruckig::DynamicDOFs>& in) {
  const auto& point = path.points(i);
  if (point.velocities_size()) return point.velocities(j);
  if (i == 0 || i + 1 == path.points_size()) return 0;
  const double before = point.positions(j) - path.points(i - 1).positions(j);
  const double after = path.points(i + 1).positions(j) - point.positions(j);
  if (before * after <= 0) return 0;
  const double t = GetTrajectoryPointTimeSeconds(path, i);
  const double left = t - GetTrajectoryPointTimeSeconds(path, i - 1);
  const double right = GetTrajectoryPointTimeSeconds(path, i + 1) - t;
  if (left <= 0 || right <= 0) return 0;
  // Leave enough distance on both sides to ramp to or from a stop.
  const double distance = std::min(std::abs(before), std::abs(after));
  const double speed = std::min(
      {std::abs(before) / left, std::abs(after) / right, in.max_velocity[j],
       std::sqrt(in.max_acceleration[j] * distance),
       std::cbrt(in.max_jerk[j] * distance * distance * 0.25)});
  return std::copysign(speed, before);
}

bool Smooth(const Path& path, const TimeParameterizationOptions& options,
            Path* output) {
  const int n = path.joint_names_size();
  if (n <= 0 || path.points_size() < 2) return false;
  auto sized = [n](int size) { return size == 0 || size == n; };
  if (!sized(options.max_velocity_vector_size()) ||
      !sized(options.max_acceleration_vector_size()) ||
      !sized(options.max_jerk_vector_size()))
    return false;

  ruckig::Ruckig<ruckig::DynamicDOFs> solver(static_cast<std::size_t>(n));
  ruckig::InputParameter<ruckig::DynamicDOFs> in(n);
  ruckig::Trajectory<ruckig::DynamicDOFs> segment(n);
  for (int j = 0; j < n; ++j) {
    in.max_velocity[j] = options.max_velocity_vector_size()
                             ? options.max_velocity_vector(j)
                             : options.max_velocity();
    in.max_acceleration[j] = options.max_acceleration_vector_size()
                                 ? options.max_acceleration_vector(j)
                                 : options.max_acceleration();
    in.max_jerk[j] = options.max_jerk_vector_size()
                         ? options.max_jerk_vector(j)
                         : 10 * in.max_acceleration[j];
    if (!Positive(in.max_velocity[j]) || !Positive(in.max_acceleration[j]) ||
        !Positive(in.max_jerk[j]))
      return false;
  }
  // A geometric input may be completely untimed. Once any stamp is set,
  // require a strictly increasing sequence, including the first interval.
  const bool timed = std::any_of(
      path.points().begin(), path.points().end(), [](const auto& point) {
        return GetDurationSeconds(point.time_from_start()) != 0;
      });
  double previous = -1;
  for (const auto& point : path.points()) {
    const double stamp = GetDurationSeconds(point.time_from_start());
    if (timed && stamp <= previous) return false;
    previous = stamp;
    if (point.time_from_start().sec() < 0 ||
        point.time_from_start().nanosec() < 0 ||
        point.time_from_start().nanosec() >= 1000000000 ||
        point.positions_size() != n || !sized(point.velocities_size()) ||
        !sized(point.accelerations_size()) ||
        point.effort_size() != path.points(0).effort_size() ||
        !sized(point.effort_size()))
      return false;
    for (int j = 0; j < n; ++j) {
      if (!std::isfinite(point.positions(j)) ||
          (point.velocities_size() &&
           !(std::abs(point.velocities(j)) <= in.max_velocity[j])) ||
          (point.accelerations_size() &&
           !(std::abs(point.accelerations(j)) <= in.max_acceleration[j])) ||
          (point.effort_size() && !std::isfinite(point.effort(j))))
        return false;
    }
  }
  *output->mutable_header() = path.header();
  *output->mutable_joint_names() = path.joint_names();
  std::vector<double> q(n), v(n), a(n);
  double elapsed = GetTrajectoryPointTimeSeconds(path, 0);
  const auto at_rest = [&](int i) {
    for (int j = 0; j < n; ++j) {
      if (BoundaryVelocity(path, i, j, in) != 0 ||
          (path.points(i).accelerations_size() && path.points(i).accelerations(j) != 0))
        return false;
    }
    return true;
  };
  const auto append = [&](int i, double stretch, bool& retry) {
    const auto& from = path.points(i);
    const auto& to = path.points(i + 1);
    for (int j = 0; j < n; ++j) {
      in.current_position[j] = from.positions(j);
      in.target_position[j] = to.positions(j);
      in.current_velocity[j] = BoundaryVelocity(path, i, j, in);
      in.target_velocity[j] =
          BoundaryVelocity(path, i + 1, j, in);
      // Adjacent segments must share the same boundary velocity. Only
      // inferred derivatives may be relaxed during duration extension.
      if (!from.velocities_size()) in.current_velocity[j] /= stretch;
      if (!to.velocities_size()) in.target_velocity[j] /= stretch;
      in.current_acceleration[j] =
          from.accelerations_size() ? from.accelerations(j) : 0;
      in.target_acceleration[j] =
          to.accelerations_size() ? to.accelerations(j) : 0;
    }
    const double dt = GetTrajectoryPointTimeSeconds(path, i + 1) -
                      GetTrajectoryPointTimeSeconds(path, i);
    if (dt < 0) return false;
    in.minimum_duration = dt * stretch;
    if (solver.calculate(in, segment) != ruckig::Result::Working) {
      retry = true;
      return false;
    }
    const double duration = segment.get_duration();
    if (!Positive(duration) || duration / kPeriod > kMaxSamples ||
        elapsed + duration > std::numeric_limits<int32_t>::max()) return false;
    const int samples = static_cast<int>(std::ceil(duration / kPeriod));
    if (output->points_size() + samples + (i == 0) > kMaxSamples) return false;
    const auto extrema = segment.get_position_extrema();
    for (int j = 0; j < n; ++j) {
      if (!std::isfinite(extrema[j].min) || !std::isfinite(extrema[j].max))
        return false;
      if (extrema[j].min <
              std::min(from.positions(j), to.positions(j)) - 1e-8 ||
          extrema[j].max > std::max(from.positions(j), to.positions(j)) + 1e-8) {
        retry = true;
        return false;
      }
    }
    for (int k = i == 0 ? 0 : 1; k <= samples; ++k) {
      const double fraction = static_cast<double>(k) / samples;
      const double t = duration * fraction;
      segment.at_time(t, q, v, a);
      auto* point = output->add_points();
      for (int j = 0; j < n; ++j) {
        if (!std::isfinite(q[j]) ||
            !(std::abs(v[j]) <= in.max_velocity[j] + 1e-8) ||
            !(std::abs(a[j]) <= in.max_acceleration[j] + 1e-8) ||
            (k == samples &&
             (std::abs(q[j] - to.positions(j)) > 1e-8 ||
              std::abs(v[j] - in.target_velocity[j]) > 1e-8 ||
              std::abs(a[j] - in.target_acceleration[j]) > 1e-8))) {
          return false;
        }
        if (k > 0) {
          const auto& prior = output->points(output->points_size() - 2);
          if (std::abs(a[j] - prior.accelerations(j)) >
              in.max_jerk[j] * (duration / samples) + 1e-8)
            return false;
        }
        point->add_positions(k == samples ? to.positions(j) : q[j]);
        point->add_velocities(v[j]);
        point->add_accelerations(a[j]);
        if (from.effort_size())
          point->add_effort((1 - fraction) * from.effort(j) +
                            fraction * to.effort(j));
      }
      SetDurationSeconds(elapsed + t, point->mutable_time_from_start());
      const int index = output->points_size() - 1;
      if (index > 0 && GetTrajectoryPointTimeSeconds(*output, index) <=
                           GetTrajectoryPointTimeSeconds(*output, index - 1))
        return false;
    }
    elapsed += duration;
    return true;
  };

  // Separate batches only at existing full stops. A nonzero shared velocity
  // or acceleration requires both adjacent intervals to be retimed together.
  for (int start = 0; start + 1 < path.points_size();) {
    int end = start + 1;
    while (end + 1 < path.points_size() && !at_rest(end)) ++end;
    const int saved_size = output->points_size();
    const double saved_time = elapsed;
    double stretch = 1;
    for (;;) {
      bool retry = false;
      int i = start;
      while (i < end && append(i, stretch, retry)) ++i;
      if (i == end) break;
      stretch *= 1.1;
      if (!retry || stretch > 50) return false;
      while (output->points_size() > saved_size) output->mutable_points()->RemoveLast();
      elapsed = saved_time;
    }
    start = end;
  }
  return true;
}
#endif
}  // namespace

bool ApplyRuckigTrajectorySmoothing(
    Path* trajectory, const TimeParameterizationOptions& options) {
#ifdef AUTOMANIP_HAS_RUCKIG
  if (!trajectory) return false;
  Path smoothed;
  if (!Smooth(*trajectory, options, &smoothed) ||
      !ValidateTimedTrajectory(smoothed))
    return false;
  trajectory->Swap(&smoothed);
  return true;
#else
  (void)trajectory;
  (void)options;
  return false;
#endif
}

bool ApplyRuckigTrajectorySmoothing(Path* trajectory) {
  TimeParameterizationOptions options;
  options.set_max_velocity(1.0);
  options.set_max_acceleration(2.0);
  return ApplyRuckigTrajectorySmoothing(trajectory, options);
}

}  // namespace trajectory
}  // namespace automanip
