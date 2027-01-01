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
 * @file coverage_export.cpp
 * @brief Coverage geometry, motion profiles and execution messages.
 */

#include "autonomy/task/navigation/coverage/coverage_export.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "autonomy/common/math/math_utils.hpp"
#include "autonomy/planning/planner/fields2cover/cleaning_planner.hpp"
#include "autonomy/planning/planner/fields2cover/utils/spatial_index.hpp"
#include "autonomy/task/navigation/coverage/region_orderer.hpp"
#include "autonomy/task/navigation/coverage/region_segmenter.hpp"
#include "autonomy/task/navigation/coverage/route_geometry.hpp"

namespace autonomy::task::coverage {

namespace {

// The final stop pose is appended separately from the state samples.
constexpr int kMaxStateSamples = 1000000;

/** @brief Counts samples before narrowing to the protobuf repeated-field size.
 */
int StateSampleCount(double length, double step) {
  if (!std::isfinite(length) || length < 0.0) {
    throw RequestException(
        "Coverage state length must be finite and nonnegative");
  }
  const double count = std::ceil(length / step);
  if (count > kMaxStateSamples) {
    throw RequestException("Coverage path exceeds one million sampled poses");
  }
  return std::max(1, static_cast<int>(count));
}

F2CPoint OutputPoint(const F2CPoint& point, const F2CField& field,
                     bool cartesian) {
  auto result = point + field.GetRefPoint();
  if (!cartesian)
    result =
        f2c::Transform::transform(result, field.GetCRS(), field.GetPrevCRS());
  return result;
}
using CleanPoint = std::pair<double, double>;

bool NearlyEqual(const CleanPoint& a, const CleanPoint& b) {
  return std::hypot(a.first - b.first, a.second - b.second) < 1e-8;
}

bool IsSpike(const CleanPoint& previous, const CleanPoint& current,
             const CleanPoint& next) {
  const double ax = previous.first - current.first;
  const double ay = previous.second - current.second;
  const double bx = next.first - current.first;
  const double by = next.second - current.second;
  return std::abs(::autonomy::common::math::CrossProd(ax, ay, bx, by)) < 1e-9 &&
         ::autonomy::common::math::InnerProd(ax, ay, bx, by) < 0.0;
}

std::vector<CleanPoint> CleanRing(const F2CLinearRing& ring) {
  std::vector<CleanPoint> points;
  points.reserve(ring.size());
  for (const auto& point : ring) {
    const CleanPoint value{point.GetX(), point.GetY()};
    if (points.empty() || !NearlyEqual(points.back(), value)) {
      points.push_back(value);
    }
  }
  if (points.size() > 1 && NearlyEqual(points.front(), points.back())) {
    points.pop_back();
  }
  bool changed = true;
  while (changed && points.size() > 3) {
    changed = false;
    for (std::size_t index = 0; index < points.size(); ++index) {
      const auto& previous =
          points[(index + points.size() - 1) % points.size()];
      const auto& current = points[index];
      const auto& next = points[(index + 1) % points.size()];
      if (IsSpike(previous, current, next)) {
        points.erase(points.begin() + static_cast<std::ptrdiff_t>(index));
        changed = true;
        break;
      }
    }
  }
  double signed_area = 0.0;
  for (std::size_t index = 0; index < points.size(); ++index) {
    const auto& current = points[index];
    const auto& next = points[(index + 1) % points.size()];
    signed_area += current.first * next.second - next.first * current.second;
  }
  if (signed_area < 0.0) {
    std::reverse(points.begin(), points.end());
  }
  return points;
}

}  // namespace

/// Export consistently oriented rings, excluding collapsed display polygons.
void AppendRegionPolygons(const F2CCells& cells,
                          proto::CoverageRegion* region) {
  for (const auto& cell : cells) {
    for (const auto& ring : cell) {
      const auto points = CleanRing(ring);
      if (points.size() < 3) continue;
      auto* polygon = region->add_polygons();
      polygon->mutable_coordinates()->Reserve(static_cast<int>(points.size()));
      for (const auto& [x, y] : points) {
        auto* coordinate = polygon->add_coordinates();
        coordinate->set_axis1(x);
        coordinate->set_axis2(y);
      }
    }
  }
}

void ApplyMotionLimits(F2CPath& path, const Configuration& config) {
  if (config.max_linear_accel > 0.0 && config.max_linear_decel > 0.0) {
    f2c::ApplyTrapezoidalVelocityProfile(
        &path, config.cruise_speed, config.turn_speed, config.max_linear_accel,
        config.max_linear_decel, config.max_angular_speed,
        config.max_lateral_accel);
  } else {
    f2c::ApplyCurvatureSpeedLimits(&path, config.max_angular_speed,
                                   config.max_lateral_accel);
  }
}

void ExportSwaths(const F2CSwaths& swaths, const F2CField& field,
                  const std::string& frame, bool cartesian, bool ordered,
                  proto::PathComponents& output) {
  output.set_frame_id(frame);
  output.set_swaths_ordered(ordered);
  for (const auto& swath : swaths) {
    auto* msg = output.add_swaths();
    msg->set_id(swath.GetId());
    msg->set_width(swath.GetWidth());
    auto* path = msg->mutable_path();
    path->mutable_header()->set_frame_id(frame);
    const auto line = swath.GetPath();
    if (line.size() == 0) continue;
    path->mutable_poses()->Reserve(static_cast<int>(line.size()));
    const double heading = swath.GetInAngle();
    for (const auto& point : line) {
      AppendPose(*path, OutputPoint(point, field, cartesian), heading);
    }
  }
}

void ReservePathCapacity(ComputeAction::Result& output, int states, int poses) {
  auto* nav = output.mutable_nav_path();
  auto* components = output.mutable_coverage_path();
  constexpr int kMaxSize = std::numeric_limits<int>::max();
  const int largest =
      std::max({nav->poses_size(), components->velocities_size(),
                components->is_backward_size()});
  if (states < 0 || poses < 0 ||
      states > kMaxSize - components->states_size() ||
      poses > kMaxSize - largest) {
    throw RequestException("Coverage path exceeds protobuf capacity");
  }
  nav->mutable_poses()->Reserve(nav->poses_size() + poses);
  components->mutable_states()->Reserve(components->states_size() + states);
  components->mutable_velocities()->Reserve(components->velocities_size() +
                                            poses);
  components->mutable_is_backward()->Reserve(components->is_backward_size() +
                                             poses);
}

void ExportPath(const F2CPath& path, const F2CField& field,
                const std::string& frame, bool cartesian, double step,
                ComputeAction::Result& output) {
  if (!std::isfinite(step) || step <= 0.0) {
    throw RequestException(
        "Coverage sample spacing must be finite and positive");
  }
  // Validate the full request before touching the destination. Recompute the
  // inexpensive counts during emission instead of storing a per-state buffer.
  int samples = 0;
  const int existing = output.nav_path().poses_size();
  for (const auto& state : path) {
    const int count = StateSampleCount(state.len, step);
    if (count > kMaxStateSamples - existing - samples) {
      throw RequestException("Coverage path exceeds one million sampled poses");
    }
    samples += count;
  }
  if (path.size() > 0) ++samples;
  auto* components = output.mutable_coverage_path();
  components->set_frame_id(frame);
  components->set_contains_turns(true);
  components->set_swaths_ordered(true);
  auto* nav = output.mutable_nav_path();
  nav->mutable_header()->set_frame_id(frame);
  ReservePathCapacity(output, static_cast<int>(path.size()), samples);
  const auto& reference = field.GetRefPoint();
  NavPath* current_turn = nullptr;
  for (const auto& state : path) {
    const auto p = OutputPoint(state.point, field, cartesian);
    auto* msg = components->add_states();
    msg->set_x(p.GetX());
    msg->set_y(p.GetY());
    msg->set_z(p.GetZ());
    msg->set_angle(state.angle);
    msg->set_len(state.len);
    msg->set_direction(static_cast<int>(state.dir));
    msg->set_type(static_cast<int>(state.type));
    msg->set_velocity(state.velocity);
    if (!f2c::types::IsWorkSection(state.type)) {
      if (!current_turn) {
        current_turn = components->add_turns();
        current_turn->mutable_header()->set_frame_id(frame);
      }
      AppendPose(*current_turn, p, state.angle);
    } else
      current_turn = nullptr;
    const int count = StateSampleCount(state.len, step);
    const bool backward = state.dir == f2c::types::PathDirection::BACKWARD;
    const double signed_length = state.len * static_cast<int>(state.dir);
    const double cosine = cartesian ? std::cos(state.angle) : 0.0;
    const double sine = cartesian ? std::sin(state.angle) : 0.0;
    for (int i = 0; i < count; ++i) {
      const double distance = signed_length * i / count;
      if (cartesian) {
        // GetPointFromAngle constructs a planar point. Preserve its zero local
        // elevation and apply the field offset after interpolation.
        AppendPose(*nav,
                   state.point.GetX() + distance * cosine + reference.GetX(),
                   state.point.GetY() + distance * sine + reference.GetY(),
                   reference.GetZ(), state.angle);
      } else {
        const auto sample =
            state.point.GetPointFromAngle(state.angle, distance);
        AppendPose(*nav, OutputPoint(sample, field, false), state.angle);
      }
      components->add_velocities(state.velocity);
      components->add_is_backward(backward);
    }
  }
  if (path.size()) {
    AppendPose(*nav, OutputPoint(path.AtEnd(), field, cartesian),
               path.back().angle);
    components->add_velocities(0);
    components->add_is_backward(path.back().dir ==
                                f2c::types::PathDirection::BACKWARD);
  }
}

void ExportGridRegions(const proto::CoverageRequest& goal,
                       const F2CField& master, const F2CCells& field,
                       const F2CSwaths& swaths, const F2CPath& path,
                       ComputeAction::Result& result) {
  const auto& states = result.coverage_path().states();
  if (path.size() != static_cast<std::size_t>(states.size())) {
    throw RequestException(
        "Grid region state count differs from the local path");
  }
  const auto& reference = master.GetRefPoint();
  RegionSegmenter::Options options;
  options.columns = goal.region_columns() > 0 ? goal.region_columns() : 2;
  options.rows = goal.region_rows() > 0 ? goal.region_rows() : 2;
  const auto regions = RegionSegmenter::GridSplit(field, options);
  std::vector<std::pair<double, double>> centroids;
  centroids.reserve(regions.size());
  for (const auto& cells : regions) {
    if (cells.IsEmpty()) {
      centroids.emplace_back(0.0, 0.0);
      continue;
    }
    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;
    for (const auto& point : cells.GetCellBorder(0)) {
      sum_x += point.GetX() + reference.GetX();
      sum_y += point.GetY() + reference.GetY();
      ++count;
    }
    centroids.emplace_back(count > 0 ? sum_x / count : 0.0,
                           count > 0 ? sum_y / count : 0.0);
  }
  const double start_x =
      goal.use_start_pose() ? goal.start_pose().axis1() : 0.0;
  const double start_y =
      goal.use_start_pose() ? goal.start_pose().axis2() : 0.0;
  const auto ordered = RegionOrderer::Order(centroids, start_x, start_y);
  if (ordered.order.size() != regions.size()) {
    throw RequestException("Cannot order all coverage regions");
  }
  result.set_travel_distance(ordered.distance);
  using Index = f2c::SpatialIndex;
  std::vector<Index::Entry> entries;
  entries.reserve(regions.size());
  std::vector<int> output_indices(regions.size());
  int region_index = 0;
  for (const auto index : ordered.order) {
    const auto& local = regions[index];
    const auto display = local + reference;
    if (local.IsEmpty() || display.IsEmpty()) {
      continue;
    }
    auto* region = result.add_regions();
    region->set_id(region_index);
    region->set_order(region_index + 1);
    region->set_name("Region " + std::to_string(region_index + 1));
    region->set_color_index(region_index % 8);
    const double area = RegionSegmenter::Area(display);
    region->set_area(area);
    AppendRegionPolygons(display, region);
    region->set_coverage(f2c::obj::FieldCoverage().ComputeCost(local, swaths));
    const auto bounds = local.GetEnvelope();
    output_indices[index] = result.regions_size() - 1;
    ++region_index;
    entries.emplace_back(Index::Box(Index::Point(bounds.MinX, bounds.MinY),
                                    Index::Point(bounds.MaxX, bounds.MaxY)),
                         index);
  }

  // Index the small set of local regions, not the potentially large path.
  // Visit all candidates at shared boundaries and let IsPointIn decide.
  const Index region_index_tree(entries);
  const auto visit_regions = [&](const F2CPoint& point, const auto& visit) {
    region_index_tree.AnyContaining(
        point.GetX(), point.GetY(), [&](std::size_t position) {
          const auto& local = regions[position];
          if (local.IsPointIn(point)) {
            visit(*result.mutable_regions(output_indices[position]));
          }
          return false;
        });
  };
  for (const auto& swath : swaths) {
    visit_regions(swath.StartPoint(), [](proto::CoverageRegion& region) {
      region.set_swath_count(region.swath_count() + 1);
    });
  }
  // Query local positions in execution order, then copy the projected state.
  for (int i = 0; i < states.size(); ++i) {
    visit_regions(path[i].point, [&](proto::CoverageRegion& region) {
      *region.add_states() = states.Get(i);
    });
  }
}

}  // namespace autonomy::task::coverage
