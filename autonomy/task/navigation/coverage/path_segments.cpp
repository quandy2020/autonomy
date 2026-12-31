/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file path_segments.cpp
 * @brief Native complete-coverage path segments implementation.
 */

#include "autonomy/task/navigation/coverage/path_segments.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace autonomy::task::coverage {
namespace {
/**
 * @brief Maximum longitudinal spacing between transport poses.
 */
constexpr double kMaxPoseSpacing = 0.25;
void AppendPose(NavPath& path, double x, double y, double z, double yaw) {
  auto* p = path.add_poses();
  p->mutable_header()->CopyFrom(path.header());
  p->mutable_pose()->mutable_position()->set_x(x);
  p->mutable_pose()->mutable_position()->set_y(y);
  p->mutable_pose()->mutable_position()->set_z(z);
  p->mutable_pose()->mutable_orientation()->set_z(std::sin(yaw / 2));
  p->mutable_pose()->mutable_orientation()->set_w(std::cos(yaw / 2));
}
}  // namespace

std::vector<Segment> BuildTransferSegments(
    const NavPath& path, const automsgs::msgs::geometry_msgs::PoseStamped& target,
    size_t max_poses, const CancelChecker& canceled) {
  if (max_poses < 2 || path.poses_size() < 2 ||
      path.header().frame_id() != target.header().frame_id()) {
    return {};
  }
  const auto& last = path.poses(path.poses_size() - 1).pose().position();
  const auto& goal = target.pose().position();
  const double gap = std::hypot(last.x() - goal.x(), last.y() - goal.y());
  if (!std::isfinite(gap) || gap > 0.10) return {};

  std::vector<Segment> parts;
  const size_t count = path.poses_size();
  const size_t stride = std::min(max_poses, count) - 1;
  parts.reserve(1 + (count - 2) / stride);
  for (size_t first = 0; first < count - 1; first += stride) {
    if (canceled && canceled()) return {};
    auto& part = parts.emplace_back();
    *part.path.mutable_header() = path.header();
    const size_t end = std::min(first + stride + 1, count);
    part.path.mutable_poses()->Reserve(static_cast<int>(end - first));
    for (size_t i = first; i < end; ++i) {
      const auto& pose = path.poses(static_cast<int>(i));
      if (i > first) {
        const auto& a = path.poses(static_cast<int>(i - 1)).pose().position();
        const auto& b = pose.pose().position();
        part.length += std::hypot(b.x() - a.x(), b.y() - a.y());
        if (!std::isfinite(part.length)) return {};
      }
      *part.path.add_poses() = pose;
    }
  }
  return parts;
}

std::vector<Segment> BuildSegments(const ComputeAction::Result& plan,
                                   size_t max_poses, bool reverse_supported,
                                   bool merge_speed_segments) {
  if (max_poses < 2 || max_poses > 500)
    throw RequestException("Transport segment pose budget must be 2..500");
  if (plan.error_code() != proto::NONE || plan.coverage_path().states().empty())
    throw RequestException("Missing successful coverage path states");
  std::vector<Segment> segments;
  Segment current;
  current.path.mutable_header()->set_frame_id(
      plan.nav_path().header().frame_id());
  auto flush = [&] {
    if (current.path.poses_size() >= 2 && current.length > 1e-8)
      segments.push_back(std::move(current));
    current = Segment();
    current.path.mutable_header()->set_frame_id(
        plan.nav_path().header().frame_id());
  };
  for (const auto& state : plan.coverage_path().states()) {
    if (state.len() >= 0.0 && state.len() < 1e-8) {
      // Do not merge equal-speed runs across an explicit stop or spin.
      if (state.velocity() == 0.0 ||
          state.type() == static_cast<int>(f2c::types::PathSectionType::SPIN)) {
        flush();
      }
      continue;
    }
    if (!std::isfinite(state.x()) || !std::isfinite(state.y()) ||
        !std::isfinite(state.angle()) || !std::isfinite(state.len()) ||
        !std::isfinite(state.velocity()) || state.velocity() <= 0.0 ||
        state.len() < 0 || (state.direction() != 1 && state.direction() != -1))
      throw RequestException("Invalid state in execution path");
    const bool backwards = state.direction() < 0;
    const bool work = f2c::types::IsWorkSection(
        static_cast<f2c::types::PathSectionType>(state.type()));
    const bool transit = state.type() ==
                         static_cast<int>(f2c::types::PathSectionType::TRANSIT);
    if (backwards && !reverse_supported)
      throw CoverageException(
          "Configured controller has no reverse execution contract");
    if (current.path.poses_size() > 0) {
      const auto& end = current.path.poses(current.path.poses_size() - 1).pose().position();
      const bool speed_change = std::abs(current.velocity - state.velocity()) > 1e-6;
      if (current.work != work || current.transit != transit ||
          current.backward != backwards || (!merge_speed_segments && speed_change) ||
          (merge_speed_segments && std::hypot(end.x() - state.x(), end.y() - state.y()) > 1e-6)) {
        flush();
      }
    }
    current.transit = transit;
    current.work = work;
    current.backward = backwards;
    if (current.path.poses_size() == 0)
      AppendPose(current.path, state.x(), state.y(), state.z(), state.angle());
    // Keep every state dense enough for lookahead control and for the
    // AutoViz full-path overlay instead of a single long hop.
    const int steps = std::max(
        1, static_cast<int>(std::ceil(state.len() / kMaxPoseSpacing)));
    const double direction_x = std::cos(state.angle()) * state.direction();
    const double direction_y = std::sin(state.angle()) * state.direction();
    const double step_length = state.len() / static_cast<double>(steps);
    for (int step = 1; step <= steps; ++step) {
      if (static_cast<std::size_t>(current.path.poses_size()) >= max_poses) {
        // Continue the same state in a new transport segment; the next
        // segment repeats the pose this one stopped at so the geometry
        // stays continuous.
        const auto carry = current.path.poses(current.path.poses_size() - 1);
        flush();
        current.transit = transit;
        current.work = work;
        current.backward = backwards;
        *current.path.add_poses() = carry;
      }
      // Apply the cap only after the pose budget check. A state starting
      // on a full chunk belongs exclusively to the following chunk.
      current.velocity = current.path.poses_size() == 1
                             ? state.velocity()
                             : std::min(current.velocity, state.velocity());
      const double travelled =
          state.len() * static_cast<double>(step) / static_cast<double>(steps);
      AppendPose(current.path, state.x() + direction_x * travelled,
                 state.y() + direction_y * travelled, state.z(),
                 state.angle());
      current.length += step_length;
    }
  }
  flush();
  if (segments.empty())
    throw RequestException("No executable coverage segments");
  return segments;
}

namespace {

// Walk away from the obstacle toward either endpoint. Preserve the original
// pose ordering and orientation on both sides of the gap.
std::optional<Segment> ClearWorkPart(const Segment& segment, int blocked,
                                    double clearance, bool suffix) {
  const auto& path = segment.path;
  if (!segment.work || segment.transit || segment.backward || blocked < 0 ||
      blocked >= path.poses_size() || !std::isfinite(clearance) || clearance <= 0.0) {
    return std::nullopt;
  }
  const auto distance = [&path](int from, int to) {
    const auto& a = path.poses(from).pose().position();
    const auto& b = path.poses(to).pose().position();
    return std::hypot(a.x() - b.x(), a.y() - b.y());
  };
  const double chord = distance(0, path.poses_size() - 1);
  if (!std::isfinite(chord) || std::abs(chord - segment.length) > 1e-6) {
    return std::nullopt;
  }
  const int endpoint = suffix ? path.poses_size() - 1 : 0;
  const int step = suffix ? 1 : -1;
  int boundary = blocked;
  while (boundary != endpoint && distance(boundary, blocked) < clearance) {
    boundary += step;
  }
  const double length = distance(boundary, endpoint);
  if (boundary == endpoint || !std::isfinite(length) || length < clearance) {
    return std::nullopt;
  }
  Segment part = segment;
  if (suffix) {
    part.path.mutable_poses()->DeleteSubrange(0, boundary);
  } else {
    part.path.mutable_poses()->DeleteSubrange(boundary + 1,
                                            path.poses_size() - boundary - 1);
  }
  part.length = length;
  return part;
}

}  // namespace

std::optional<Segment> ClearWorkPrefix(const Segment& segment, int blocked,
                                       double clearance) {
  return ClearWorkPart(segment, blocked, clearance, false);
}

std::optional<Segment> ClearWorkSuffix(const Segment& segment, int blocked,
                                       double clearance) {
  return ClearWorkPart(segment, blocked, clearance, true);
}

double TrimObservedPrefix(Segment* segment, const F2CPath& trace,
                          size_t first_state, double tolerance) {
  if (!segment || !segment->work || segment->backward || segment->transit ||
      segment->path.poses_size() < 2 || first_state >= trace.size() ||
      !std::isfinite(tolerance) || tolerance <= 0.0) {
    return 0.0;
  }
  auto& path = segment->path;
  const auto& origin = path.poses(0).pose().position();
  const auto& end = path.poses(path.poses_size() - 1).pose().position();
  const double length = std::hypot(end.x() - origin.x(), end.y() - origin.y());
  if (!std::isfinite(length) || length <= 2.0 * tolerance ||
      std::abs(length - segment->length) > 1e-6) {
    return 0.0;
  }
  const double dx = (end.x() - origin.x()) / length;
  const double dy = (end.y() - origin.y()) / length;
  F2CPoint previous(origin.x(), origin.y());
  double progress = 0.0;
  for (size_t i = first_state; i < trace.size(); ++i) {
    const auto& observation = trace[i];
    if (!f2c::types::IsWorkSection(observation.type) ||
        observation.point.Distance(previous) > (i == first_state ? tolerance : 1e-6)) {
      return 0.0;
    }
    previous = observation.AtEnd();
    const double x = previous.GetX() - origin.x();
    const double y = previous.GetY() - origin.y();
    const double along = x * dx + y * dy;
    if (!std::isfinite(along) || std::abs(x * dy - y * dx) > tolerance ||
        along < progress - 1e-6 || along > length + tolerance) {
      return 0.0;
    }
    progress = along;
  }
  const double cut = std::min(progress, length) - tolerance;
  if (cut <= tolerance) return 0.0;
  int first = 0;
  while (first + 1 < path.poses_size()) {
    const auto& next = path.poses(first + 1).pose().position();
    if ((next.x() - origin.x()) * dx + (next.y() - origin.y()) * dy > cut) break;
    ++first;
  }
  const double x = origin.x() + cut * dx;
  const double y = origin.y() + cut * dy;
  if (first > 0) path.mutable_poses()->DeleteSubrange(0, first);
  auto* start = path.mutable_poses(0)->mutable_pose()->mutable_position();
  start->set_x(x);
  start->set_y(y);
  segment->length -= cut;
  return cut;
}

std::vector<Segment> BuildRecoverySegments(F2CSwaths strips, F2CPoint cursor,
                                           const std::string& frame,
                                           const Configuration& config,
                                           const F2CCells* remaining) {
  constexpr size_t kMaxRecoveryStrips = 64;
  std::vector<Segment> result;
  F2CField field;
  field.SetRefPoint(F2CPoint(0.0, 0.0));
  // The residual only shrinks. A strip's last measured gain is an upper
  // bound for later iterations, avoiding many expensive polygon clips.
  F2CCells residual;
  std::vector<double> gains;
  if (remaining) {
    residual = *remaining;
    gains.reserve(strips.size());
    for (const auto& strip : strips) gains.push_back(strip.Length() * strip.GetWidth());
  }
  const size_t count = std::min<size_t>(strips.size(), kMaxRecoveryStrips);
  for (size_t i = 0; i < count; ++i) {
    if (remaining && residual.IsEmpty()) break;
    size_t selected = strips.size();
    double best_score = 0.0;
    double nearest = std::numeric_limits<double>::infinity();
    bool reverse = false;
    for (size_t j = i; j < strips.size(); ++j) {
      const auto& candidate = strips[j];
      const double start = cursor.Distance(candidate.StartPoint());
      const double end = cursor.Distance(candidate.EndPoint());
      const double approach = std::min(start, end);
      double score = 0.0;
      if (remaining) {
        const double travel = approach + candidate.Length();
        if (travel <= 0.0 || gains[j] <= 1e-9 || gains[j] < best_score * travel) {
          continue;
        }
        gains[j] = candidate.Area(residual);
        if (!std::isfinite(gains[j]) || gains[j] <= 1e-9) continue;
        score = gains[j] / travel;
      }
      if (score > best_score || (score == best_score && approach < nearest)) {
        best_score = score;
        nearest = approach;
        selected = j;
        reverse = end < start;
      }
    }
    if (selected == strips.size()) break;
    if (selected != i) {
      std::iter_swap(strips.begin() + i, strips.begin() + selected);
      if (remaining) std::swap(gains[i], gains[selected]);
    }
    auto& strip = strips[i];
    if (reverse) strip.Reverse();
    F2CPath path;
    path.AppendSwath(strip, config.cruise_speed);
    ApplyMotionLimits(path, config);
    ComputeAction::Result plan;
    ExportPath(path, field, frame, true, config.turn_point_distance, plan);
    auto chunks = BuildSegments(plan, config.max_transport_poses, false,
                                config.merge_speed_segments);
    chunks.front().requires_approach = true;
    for (auto& chunk : chunks) result.push_back(std::move(chunk));
    cursor = strip.EndPoint();
    if (remaining) residual = residual.difference(strip.AreaCovered());
  }
  return result;
}

}  // namespace autonomy::task::coverage
