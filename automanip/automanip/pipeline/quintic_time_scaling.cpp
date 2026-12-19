// Copyright 2026 The Openbot Authors
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/pipeline/motion_plan_request.hpp"
#include "automanip/pipeline/time_parameterization.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"

namespace automanip {
namespace trajectory {
namespace {
using Path = automsgs::msgs::trajectory_msgs::JointTrajectory;
constexpr int kMaxSamples = 100000;
constexpr int kMinIntervals = 8;
constexpr double kPeriod = 0.01;

// Bernstein coefficients of a single-axis polynomial over [0, 1].
template <std::size_t N>
using Curve = std::array<double, N>;

template <std::size_t N>
Curve<N - 1> Derivative(const Curve<N>& p, double duration) {
  Curve<N - 1> result;
  for (std::size_t i = 0; i + 1 < N; ++i)
    result[i] = (N - 1) * (p[i + 1] - p[i]) / duration;
  return result;
}

template <std::size_t N>
double Evaluate(Curve<N> p, double u) {
  for (std::size_t n = N - 1; n > 0; --n)
    for (std::size_t j = 0; j < n; ++j) p[j] += u * (p[j + 1] - p[j]);
  return p[0];
}

// Subdivision tightens the convex-hull bound without relying on the sample
// grid to catch velocity, acceleration or jerk peaks.
template <std::size_t N>
double Bound(Curve<N> p, int depth = 2) {
  if (!depth) {
    double peak = 0;
    for (double v : p) {
      if (!std::isfinite(v)) return std::numeric_limits<double>::infinity();
      peak = std::max(peak, std::abs(v));
    }
    return peak;
  }
  Curve<N> left, right;
  for (std::size_t i = 0; i < N; ++i) {
    left[i] = p[0];
    right[N - 1 - i] = p[N - 1 - i];
    for (std::size_t j = 0; j + 1 < N - i; ++j) p[j] = 0.5 * (p[j] + p[j + 1]);
  }
  return std::max(Bound(left, depth - 1), Bound(right, depth - 1));
}

double Duration(const Path& path, int edge) {
  return GetTrajectoryPointTimeSeconds(path, edge + 1) -
         GetTrajectoryPointTimeSeconds(path, edge);
}

double Delta(const Path& path, int edge, int j) {
  return path.points(edge + 1).positions(j) - path.points(edge).positions(j);
}

// A shared velocity at each knot and zero knot accelerations give C2
// continuity. Limit the velocity on both sides so control points stay ordered.
using Tangents = std::vector<std::vector<double>>;

Tangents KnotVelocities(const Path& path, double tolerance) {
  const int n = path.joint_names_size();
  Tangents velocities(path.points_size(), std::vector<double>(n, 0));
  for (int i = 1; i + 1 < path.points_size(); ++i) {
    auto& v = velocities[i];
    for (int j = 0; j < n; ++j) {
      const double a = Delta(path, i - 1, j) / Duration(path, i - 1);
      const double b = Delta(path, i, j) / Duration(path, i);
      if ((a > 0) == (b > 0))
        v[j] = std::copysign(std::min(std::abs(a), std::abs(b)), a);
    }
    // The furthest tangent control point is 2/5 of an interval from
    // the knot. Bound its perpendicular distance to both adjacent chords.
    double factor = 1;
    for (int edge : {i - 1, i}) {
      double dot = 0, squared = 0;
      for (int j = 0; j < n; ++j) {
        const double d = Delta(path, edge, j);
        squared += d * d;
        dot += d * v[j];
      }
      if (squared == 0) continue;
      double residual = 0;
      for (int j = 0; j < n; ++j)
        residual =
            std::hypot(residual, v[j] - dot / squared * Delta(path, edge, j));
      const double deviation = 0.4 * Duration(path, edge) * residual;
      // A collinear chord can leave a rounding residual even at zero tolerance.
      const double roundoff =
          32 * std::numeric_limits<double>::epsilon() * std::sqrt(squared);
      if (deviation > std::max(tolerance, roundoff))
        factor = std::min(factor, tolerance / deviation);
    }
    for (auto& speed : v) speed *= factor;
  }
  return velocities;
}

struct Segment {
  Curve<6> q;
  Curve<5> v;
  Curve<4> a;
};

Segment MakeSegment(const Path& path, const Tangents& velocities, int i,
                    int j) {
  const double dt = Duration(path, i);
  const double d = Delta(path, i, j);
  const double v0 = velocities[i][j], v1 = velocities[i + 1][j];
  const double start = dt * v0 / 5;
  const double end = dt * v1 / 5;
  // Use relative positions so a large joint offset does not enter differences.
  const Curve<6> q = {0, start, 2 * start, d - 2 * end, d - end, d};
  const Curve<5> v = {v0, v0, 5 * d / dt - 2 * (v0 + v1), v1, v1};
  return {q, v, Derivative(v, dt)};
}
}  // namespace

bool ApplyQuinticTimeScaling(Path* path,
                             const planner::MotionPlanRequest& request) {
  if (!path || !ValidateTimedTrajectory(*path) || path->points_size() < 2 ||
      path->points_size() > (kMaxSamples - 1) / kMinIntervals + 1 ||
      GetTrajectoryPointTimeSeconds(*path, 0) != 0)
    return false;
  TimeParameterizationOptions limits;
  if (!ResolveTimingOptions(request, *path, &limits)) return false;
  for (const auto& point : path->points()) {
    if (point.effort_size() != path->points(0).effort_size()) return false;
    for (double v : point.velocities())
      if (v != 0) return false;
    for (double a : point.accelerations())
      if (a != 0) return false;
  }
  // Stretch every axis and edge together, preserving all knot velocities
  // up to the same time scale. Do not shorten a TOTG interval.
  const auto velocities = KnotVelocities(*path, request.pb.blend_radius());
  double scale = 1;
  const int n = path->joint_names_size();
  for (int i = 0; i + 1 < path->points_size(); ++i) {
    const double dt = Duration(*path, i);
    for (int j = 0; j < n; ++j) {
      const auto s = MakeSegment(*path, velocities, i, j);
      scale = std::max(scale, Bound(s.v) / limits.max_velocity_vector(j));
      scale = std::max(
          scale, std::sqrt(Bound(s.a) / limits.max_acceleration_vector(j)));
      if (limits.max_jerk_vector_size())
        scale = std::max(scale, std::cbrt(Bound(Derivative(s.a, dt)) /
                                          limits.max_jerk_vector(j)));
    }
  }
  if (!std::isfinite(scale)) return false;
  Path result;
  *result.mutable_header() = path->header();
  *result.mutable_joint_names() = path->joint_names();
  std::vector<Segment> segments(n);
  for (int i = 0; i + 1 < path->points_size(); ++i) {
    const double start = GetTrajectoryPointTimeSeconds(*path, i) * scale;
    const double dt = Duration(*path, i) * scale;
    if (!std::isfinite(dt) || dt > kPeriod * kMaxSamples) return false;
    // Keep interior dynamics samples even for a sub-cycle segment.
    const int count =
        std::max(kMinIntervals, static_cast<int>(std::ceil(dt / kPeriod)));
    if (result.points_size() + count + (i == 0 ? 1 : 0) > kMaxSamples ||
        dt / count < 1e-9)
      return false;
    for (int j = 0; j < n; ++j)
      segments[j] = MakeSegment(*path, velocities, i, j);
    const auto& from = path->points(i);
    const auto& to = path->points(i + 1);
    for (int k = i ? 1 : 0; k <= count; ++k) {
      const double u = static_cast<double>(k) / count;
      auto* point = result.add_points();
      SetDurationSeconds(start + u * dt, point->mutable_time_from_start());
      for (int j = 0; j < n; ++j) {
        const auto& s = segments[j];
        const double a = from.positions(j), b = to.positions(j);
        point->add_positions(k == count
                                 ? b
                                 : std::clamp(a + Evaluate(s.q, u),
                                              std::min(a, b), std::max(a, b)));
        point->add_velocities(k == count ? velocities[i + 1][j] / scale
                                         : Evaluate(s.v, u) / scale);
        point->add_accelerations(
            !k || k == count ? 0 : Evaluate(s.a, u) / (scale * scale));
        if (from.effort_size())
          point->add_effort((1 - u) * from.effort(j) + u * to.effort(j));
      }
    }
  }
  if (!ValidateTimedTrajectory(result, &request)) return false;
  path->Swap(&result);
  return true;
}

}  // namespace trajectory
}  // namespace automanip
