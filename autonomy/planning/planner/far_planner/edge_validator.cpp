/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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
 * @file edge_validator.cpp
 * @brief Conservative route-model geometry and padded edge influence boxes.
 */
#include "autonomy/planning/planner/far_planner/edge_validator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "autonomy/common/logging.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {
/**
 * @brief Avoid repeating footprint inflation already performed by the map producer.
 */
autonomy::navigation::SafetyOptions EffectiveOptions(const perception::MapReadView& map,
                                                 autonomy::navigation::SafetyOptions options) {
    if (map.footprint_inflated) { options.robot_radius = 1e-9; options.horizontal_margin = 0; }
  if (map.startup_support) options.startup_support = map.startup_support;
    return options;
}
}  // namespace
namespace {
/**
 * @brief Strip the footprint so chord admission measures the obstacle surface.
 */
autonomy::navigation::SafetyOptions ChordOptions(autonomy::navigation::SafetyOptions options) {
    options.robot_radius = 1e-3;
    options.horizontal_margin = 0.0;
    return options;
}
}  // namespace
EdgeValidator::EdgeValidator(const perception::MapReadView& map,
                              autonomy::navigation::SafetyOptions options,
                              bool check_lattice)
    : safety_(map.grid,EffectiveOptions(map,options)),
      chord_safety_(map.grid, EffectiveOptions(map, ChordOptions(options))),
      revision_(map.geometry_revision),
      influence_padding_(options.robot_radius+options.horizontal_margin+map.grid->resolution()),
      check_lattice_(check_lattice) {}
bool EdgeValidator::PoseSafe(const Pose2d& pose) const { return safety_.VerifyPose(pose).safe; }
bool EdgeValidator::StartEscapable(const Pose2d& pose) const {
  if (PoseSafe(pose)) return true;
  const auto& options = safety_.options();
  const double radius = options.robot_radius + options.horizontal_margin;

  /*
   * This is only a route-start admission. Every graph edge and the goal keep
   * the strict footprint check; the command gate still bounds the actual
   * clearance-increasing escape.
   */
  if (safety_.Clearance(pose) + .02 + 1e-12 >= radius) return true;

  /*
   * A robot can be physically wedged against a wall, for example after a
   * recovery spin, while free space exists a few cells away. Refusing the whole
   * request then leaves the stack with neither a route nor an escape. Search a
   * bounded neighbourhood of one robot diameter for a certified cell; the graph
   * planner still anchors the route there and every edge and the goal keep the
   * strict footprint check.
   */
  const auto& map = safety_.map();
  const double resolution = map.resolution();
  if (!(resolution > 0.0)) return false;
  const int span = std::max(1, static_cast<int>(std::ceil(
      (2.0 * radius + resolution) / resolution)));
  const auto center = map.WorldToCell(pose);
  if (!center) return false;
  for (int dy = -span; dy <= span; ++dy) {
    for (int dx = -span; dx <= span; ++dx) {
      if (dx * dx + dy * dy > span * span) continue;
      const int x = center->x + dx;
      const int y = center->y + dy;
      if (!map.Contains(x, y)) continue;
      auto candidate = map.CellCenter(x, y);
      candidate.yaw = pose.yaw;
      if (!autonomy::navigation::IsFinite(candidate)) continue;
      if (PoseSafe(candidate)) return true;
    }
  }
  return false;
}
VisibilityEdge EdgeValidator::Validate(NodeId a, const Pose2d& from, NodeId b,
                                       const Pose2d& to, double project_distance) const {
    const double length = autonomy::navigation::Distance(from, to);
    Pose2d check_from = from;
    Pose2d check_to = to;
    if (project_distance > 0.0 && length > 1e-9) {
        /*
         * FAR ReprojectEdge pulls both endpoints inward by min(0.4 * length,
         * kProjectDist) before the polygon and clearance tests, so a chord may
         * leave a boundary vertex that sits on the measured edge.
         */
        const double trim = std::min(0.4 * length, project_distance);
        if (length > 2.0 * trim) {
            const double ux = (to.x - from.x) / length;
            const double uy = (to.y - from.y) / length;
            check_from = {from.x + ux * trim, from.y + uy * trim, from.yaw};
            check_to = {to.x - ux * trim, to.y - uy * trim, to.yaw};
        }
    }
    if (!check_lattice_) {
        /*
         * FAR validates graph chords against contour polygons, not the
         * occupancy lattice; clearances here are polygon-level only.
         */
        VisibilityEdge unchecked;
        unchecked.id = EdgeKey(a, b);
        unchecked.length = length;
        unchecked.clearance = std::numeric_limits<double>::infinity();
        unchecked.bounds = {std::min(from.x,to.x)-influence_padding_,
                            std::min(from.y,to.y)-influence_padding_,
                            std::max(from.x,to.x)+influence_padding_,
                            std::max(from.y,to.y)+influence_padding_};
        unchecked.valid = true;
        unchecked.validation_revision = revision_;
        return unchecked;
    }
    auto checked = chord_safety_.VerifySegment(check_from, check_to);
    if (!checked.safe) {
        AINFO_EVERY(500) << "FAR_CHORD_REJECT reason=" << checked.reason
                         << " clearance=" << checked.clearance
                         << " len=" << length << " radius="
                         << chord_safety_.options().robot_radius;
    }
    if (checked.safe) {
        /*
         * Graph edges are undirected. At cell boundaries conservative interval
         * checks can differ with floating-point interpolation order, so admit
         * an edge only when the same checker certifies both traversal directions.
         */
        const auto reverse = chord_safety_.VerifySegment(check_to, check_from);
        checked.safe = reverse.safe;
        checked.clearance = std::min(checked.clearance,reverse.clearance);
    }
    return {EdgeKey(a,b),length,checked.clearance,
            {std::min(from.x,to.x)-influence_padding_,std::min(from.y,to.y)-influence_padding_,
             std::max(from.x,to.x)+influence_padding_,std::max(from.y,to.y)+influence_padding_},
            checked.safe,revision_};
}
VisibilityEdge EdgeValidator::ValidateFootprint(NodeId a, const Pose2d& from,
                                                 NodeId b, const Pose2d& to) const {
    const double length = autonomy::navigation::Distance(from, to);
    auto checked = safety_.VerifySegment(from, to);
    if (checked.safe) {
        const auto reverse = safety_.VerifySegment(to, from);
        checked.safe = reverse.safe;
        checked.clearance = std::min(checked.clearance, reverse.clearance);
    }
    return {EdgeKey(a, b), length, checked.clearance,
            {std::min(from.x, to.x) - influence_padding_,
             std::min(from.y, to.y) - influence_padding_,
             std::max(from.x, to.x) + influence_padding_,
             std::max(from.y, to.y) + influence_padding_},
            checked.safe, revision_};
}

VisibilityEdge EdgeValidator::PolygonOnly(NodeId a, const Pose2d& from, NodeId b,
                                          const Pose2d& to) const {
    VisibilityEdge unchecked;
    unchecked.id = EdgeKey(a, b);
    unchecked.length = autonomy::navigation::Distance(from, to);
    unchecked.clearance = std::numeric_limits<double>::infinity();
    unchecked.bounds = {std::min(from.x,to.x)-influence_padding_,
                        std::min(from.y,to.y)-influence_padding_,
                        std::max(from.x,to.x)+influence_padding_,
                        std::max(from.y,to.y)+influence_padding_};
    unchecked.valid = true;
    unchecked.validation_revision = revision_;
    return unchecked;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
