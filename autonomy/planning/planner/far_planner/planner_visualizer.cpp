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
 * @file planner_visualizer.cpp
 * @brief FAR visibility graph, contours and route marker publication.
 */

#include "autonomy/planning/planner/far_planner/planner_visualizer.hpp"

#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"

#include <cmath>
#include <utility>

#include <automsgs/msgs/time_utils.hpp>
#include <automsgs/msgs/visualization_msgs/marker.pb.h>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {
using Marker = automsgs::msgs::visualization_msgs::Marker;

/**
 * @brief Shoelace area of an ordered planar polygon.
 */
double PolygonArea(const std::vector<Pose2d>& polygon) {
  if (polygon.size() < 3) return 0.0;
  double twice = 0.0;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto& a = polygon[i];
    const auto& b = polygon[(i + 1) % polygon.size()];
    twice += a.x * b.y - b.x * a.y;
  }
  return std::abs(twice) * 0.5;
}

Marker* AddMarker(Marker* markers, const std::string& frame_id,
                  const std::string& name, int id, Marker::Type type) {
  markers->mutable_header()->set_frame_id(frame_id);
  markers->mutable_header()->mutable_stamp()->CopyFrom(
      automsgs::msgs::builtin_interfaces::TimeNow());
  markers->set_ns(name);
  markers->set_id(id);
  markers->set_type(type);
  markers->set_action(Marker::ADD);
  markers->mutable_pose()->mutable_orientation()->set_w(1.0);
  return markers;
}
}  // namespace

PlannerVisualizer::PlannerVisualizer(std::shared_ptr<autolink::Node> node,
                                           std::string channel)
    : channel_(std::move(channel)) {
  if (!node || channel_.empty()) {
    return;
  }
  writer_ = node->CreateWriter<Markers>(channel_);
}

bool PlannerVisualizer::Publish(const VisibilityGraph& graph,
                                   const std::optional<FarRoute>& route,
                                   const std::string& frame_id) {
  if (!writer_) {
    return false;
  }

  std::uint64_t route_signature = 0;
  if (route && route->success && !route->path.poses.empty()) {
    const auto& first = route->path.poses.front();
    const auto& last = route->path.poses.back();
    route_signature = static_cast<std::uint64_t>(route->path.poses.size()) * 1315423911ULL;
    route_signature ^= static_cast<std::uint64_t>(std::llround(first.x * 1000.0));
    route_signature ^= static_cast<std::uint64_t>(std::llround(first.y * 1000.0)) << 13U;
    route_signature ^= static_cast<std::uint64_t>(std::llround(last.x * 1000.0)) << 26U;
    route_signature ^= static_cast<std::uint64_t>(std::llround(last.y * 1000.0)) << 39U;
  }
  const auto now = std::chrono::steady_clock::now();
  if (last_publish_time_ != std::chrono::steady_clock::time_point{} &&
      now - last_publish_time_ < std::chrono::milliseconds(500)) {
    return true;
  }

  Markers output;
  auto* clear = output.add_markers();
  clear->set_action(Marker::DELETEALL);

  const std::string frame = frame_id.empty() ? "map" : frame_id;

  auto* edges = AddMarker(output.add_markers(), frame, "far_edges", 1,
                          Marker::LINE_LIST);
  edges->mutable_scale()->set_x(0.018);
  edges->mutable_color()->set_r(0.0F);
  edges->mutable_color()->set_g(0.78F);
  edges->mutable_color()->set_b(0.82F);
  edges->mutable_color()->set_a(0.48F);
  edges->set_frame_locked(true);

  /*
   * FAR planner style classification: convex corners, concave corners,
   * pillars, frontier (unknown boundary) vertices and remaining samples.
   */
  const auto make_points = [&](const char* name, int id, float r, float g, float b) {
    auto* marker = AddMarker(output.add_markers(), frame, name, id, Marker::POINTS);
    marker->mutable_scale()->set_x(0.055);
    marker->mutable_scale()->set_y(0.055);
    marker->mutable_color()->set_r(r);
    marker->mutable_color()->set_g(g);
    marker->mutable_color()->set_b(b);
    marker->mutable_color()->set_a(0.90F);
    marker->set_frame_locked(true);
    return marker;
  };
  auto* nodes_convex = make_points("far_nodes_convex", 2, 0.0F, 0.92F, 0.95F);
  auto* nodes_concave = make_points("far_nodes_concave", 6, 0.98F, 0.72F, 0.16F);
  auto* nodes_pillar = make_points("far_nodes_pillar", 7, 0.85F, 0.25F, 0.85F);
  auto* nodes_other = make_points("far_nodes", 8, 0.72F, 0.76F, 0.78F);
  auto* nodes_frontier = make_points("far_nodes_frontier", 9, 0.20F, 0.90F, 0.35F);
  auto* nodes_navpoint = make_points("far_navpoints", 13, 0.98F, 0.92F, 0.20F);
  auto* nodes_active = make_points("far_nodes_active", 14, 0.30F, 0.65F, 1.0F);
  auto* nodes_covered = make_points("far_nodes_covered", 15, 0.10F, 0.95F, 0.55F);

  const auto append_point = [](Marker* marker, const Pose2d& pose) {
    auto* point = marker->add_points();
    point->set_x(pose.x);
    point->set_y(pose.y);
    point->set_z(0.055);
  };
  for (const auto& entry : graph.nodes) {
    const auto& node = entry.second;
    const auto& pose = node.pose;
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) {
      continue;
    }
    Marker* target = nodes_other;
    if (node.navpoint) target = nodes_navpoint;
    else if (node.frontier) target = nodes_frontier;
    else if (node.direct == ContourDirect::kConvex) target = nodes_convex;
    else if (node.direct == ContourDirect::kConcave) target = nodes_concave;
    else if (node.direct == ContourDirect::kPillar) target = nodes_pillar;
    append_point(target, pose);
    if (node.active) append_point(nodes_active, pose);
    if (node.covered) append_point(nodes_covered, pose);
  }

  /*
   * FAR contour polygons: normal boundaries in cyan, small pillars in magenta.
   */
  auto* polygons = AddMarker(output.add_markers(), frame, "far_planner_polygons", 10,
                             Marker::LINE_LIST);
  polygons->mutable_scale()->set_x(0.012);
  polygons->mutable_color()->set_r(0.10F);
  polygons->mutable_color()->set_g(0.62F);
  polygons->mutable_color()->set_b(0.95F);
  polygons->mutable_color()->set_a(0.55F);
  polygons->set_frame_locked(true);
  auto* pillars = AddMarker(output.add_markers(), frame, "far_planner_pillars", 11,
                            Marker::LINE_LIST);
  pillars->mutable_scale()->set_x(0.018);
  pillars->mutable_color()->set_r(0.88F);
  pillars->mutable_color()->set_g(0.22F);
  pillars->mutable_color()->set_b(0.90F);
  pillars->mutable_color()->set_a(0.75F);
  pillars->set_frame_locked(true);
  constexpr std::size_t kMaximumVisualizedPolygons = 300;
  std::size_t polygon_count = 0;
  for (const auto& entry : graph.polygons) {
    if (++polygon_count > kMaximumVisualizedPolygons) break;
    const auto& polygon = entry.second;
    if (polygon.vertices.size() < 3) continue;
    Marker* target = polygon.pillar ? pillars : polygons;
    for (std::size_t i = 0; i < polygon.vertices.size(); ++i) {
      const auto& a = polygon.vertices[i];
      const auto& b = polygon.vertices[(i + 1) % polygon.vertices.size()];
      if (!std::isfinite(a.x) || !std::isfinite(a.y) ||
          !std::isfinite(b.x) || !std::isfinite(b.y)) continue;
      auto* point = target->add_points();
      point->set_x(a.x);
      point->set_y(a.y);
      point->set_z(0.02);
      point = target->add_points();
      point->set_x(b.x);
      point->set_y(b.y);
      point->set_z(0.02);
    }
  }

  /*
   * Convex hulls are a display aid, not a free-space certificate. The room
   * boundary is a hole contour and would tint the entire map, so only solid
   * obstacle components contribute a hull.
   */
  auto* hulls = AddMarker(output.add_markers(), frame,
                          "far_planner_convex_hulls", 16, Marker::LINE_LIST);
  hulls->mutable_scale()->set_x(0.02);
  hulls->mutable_color()->set_r(1.0F);
  hulls->mutable_color()->set_g(0.58F);
  hulls->mutable_color()->set_b(0.10F);
  hulls->mutable_color()->set_a(0.85F);
  hulls->set_frame_locked(true);
  auto* hull_fill = AddMarker(output.add_markers(), frame,
                              "far_planner_convex_hull_fill", 17,
                              Marker::TRIANGLE_LIST);
  hull_fill->mutable_color()->set_r(1.0F);
  hull_fill->mutable_color()->set_g(0.58F);
  hull_fill->mutable_color()->set_b(0.10F);
  hull_fill->mutable_color()->set_a(0.12F);
  hull_fill->set_frame_locked(true);
  const auto append_hull_point = [](Marker* marker, const Pose2d& point,
                                    double z) {
    auto* vertex = marker->add_points();
    vertex->set_x(point.x);
    vertex->set_y(point.y);
    vertex->set_z(z);
  };
  for (const auto& entry : graph.polygons) {
    const auto& polygon = entry.second;
    if (polygon.hole || polygon.robot_inside || polygon.pillar ||
        polygon.vertices.size() < 3 || polygon.vertices.size() > 40) {
      continue;
    }
    const auto hull = PolygonGeometry::ConvexHull(polygon.vertices);
    if (hull.size() < 3) continue;
    /*
     * A convex hull is meaningful only for a compact obstacle. A connected
     * wall network can have a small polygon area but a hull that encloses an
     * entire room; drawing that hull would paint free space as occupied.
     */
    const double polygon_area = PolygonArea(polygon.vertices);
    const double hull_area = PolygonArea(hull);
    if (hull_area > 2.0 ||
        (polygon_area > 1e-6 && hull_area > 2.5 * polygon_area + 0.25)) {
      continue;
    }
    for (std::size_t i = 0; i < hull.size(); ++i) {
      append_hull_point(hulls, hull[i], 0.015);
      append_hull_point(hulls, hull[(i + 1) % hull.size()], 0.015);
    }
    for (std::size_t i = 1; i + 1 < hull.size(); ++i) {
      append_hull_point(hull_fill, hull[0], 0.01);
      append_hull_point(hull_fill, hull[i], 0.01);
      append_hull_point(hull_fill, hull[i + 1], 0.01);
    }
  }

  /*
   * FAR LocalBoundaryHandler equivalent: the contour edges within the local
   * range are published for the execution layer's local boundary checks.
   */
  auto* local_boundary = AddMarker(output.add_markers(), frame,
                                   "far_planner_local_boundary", 12,
                                   Marker::LINE_LIST);
  local_boundary->mutable_scale()->set_x(0.03);
  local_boundary->mutable_color()->set_r(0.20F);
  local_boundary->mutable_color()->set_g(0.90F);
  local_boundary->mutable_color()->set_b(0.35F);
  local_boundary->mutable_color()->set_a(0.80F);
  local_boundary->set_frame_locked(true);
  if (route && route->success && !route->path.poses.empty()) {
    constexpr double kLocalBoundaryRange = 5.0;
    const auto origin = route->path.poses.front();
    for (const auto& entry : graph.polygons) {
      const auto& polygon = entry.second;
      if (polygon.vertices.size() < 3) continue;
      for (std::size_t i = 0; i < polygon.vertices.size(); ++i) {
        const auto& a = polygon.vertices[i];
        const auto& b = polygon.vertices[(i + 1) % polygon.vertices.size()];
        if (autonomy::navigation::Distance(a, origin) > kLocalBoundaryRange &&
            autonomy::navigation::Distance(b, origin) > kLocalBoundaryRange) {
          continue;
        }
        auto* point = local_boundary->add_points();
        point->set_x(a.x);
        point->set_y(a.y);
        point->set_z(0.04);
        point = local_boundary->add_points();
        point->set_x(b.x);
        point->set_y(b.y);
        point->set_z(0.04);
      }
    }
  }

  /*
   * Ogre software/hardware vertex buffers have a bounded single-buffer
   * capacity. Keep the visual graph representative while the planner retains
   * the complete edge set for routing.
   */
  constexpr std::size_t kMaximumVisualizedEdges = 1500;
  const std::size_t edge_stride = std::max<std::size_t>(
      1, (graph.edges.size() + kMaximumVisualizedEdges - 1) /
             kMaximumVisualizedEdges);
  std::size_t valid_edge_index = 0;
  for (const auto& entry : graph.edges) {
    const auto& edge = entry.second;
    if (!edge.valid) {
      continue;
    }
    const auto first = graph.nodes.find(edge.id.first);
    const auto second = graph.nodes.find(edge.id.second);
    if (first == graph.nodes.end() || second == graph.nodes.end()) {
      continue;
    }
    if ((valid_edge_index++ % edge_stride) != 0) {
      continue;
    }
    const auto& a = first->second.pose;
    const auto& b = second->second.pose;
    if (!std::isfinite(a.x) || !std::isfinite(a.y) ||
        !std::isfinite(b.x) || !std::isfinite(b.y)) {
      continue;
    }
    auto* point = edges->add_points();
    point->set_x(a.x);
    point->set_y(a.y);
    point->set_z(0.05);
    point = edges->add_points();
    point->set_x(b.x);
    point->set_y(b.y);
    point->set_z(0.05);
  }

  if (route && (route->success || route->attempted) && route->path.poses.size() >= 2) {
    auto* path = AddMarker(output.add_markers(), frame, "far_route", 3,
                           Marker::LINE_STRIP);
    path->mutable_scale()->set_x(0.095);
    const bool attempted_only = route->attempted && !route->success;
    path->mutable_color()->set_r(attempted_only ? 0.95F : 0.18F);
    path->mutable_color()->set_g(attempted_only ? 0.55F : 0.30F);
    path->mutable_color()->set_b(attempted_only ? 0.12F : 0.96F);
    path->mutable_color()->set_a(attempted_only ? 0.85F : 0.96F);
    path->set_frame_locked(true);
    for (const auto& pose : route->path.poses) {
      if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) {
        continue;
      }
      auto* point = path->add_points();
      point->set_x(pose.x);
      point->set_y(pose.y);
      point->set_z(0.105);
    }
    if (path->points_size() >= 2) {
      auto* start = AddMarker(output.add_markers(), frame, "far_start", 4,
                              Marker::SPHERE);
      start->mutable_pose()->mutable_position()->set_x(route->path.poses.front().x);
      start->mutable_pose()->mutable_position()->set_y(route->path.poses.front().y);
      start->mutable_pose()->mutable_position()->set_z(0.12);
      start->mutable_scale()->set_x(0.16);
      start->mutable_scale()->set_y(0.16);
      start->mutable_scale()->set_z(0.16);
      start->mutable_color()->set_r(0.20F);
      start->mutable_color()->set_g(0.92F);
      start->mutable_color()->set_b(0.42F);
      start->mutable_color()->set_a(0.95F);

      auto* goal = AddMarker(output.add_markers(), frame, "far_goal", 5,
                             Marker::SPHERE);
      goal->mutable_pose()->mutable_position()->set_x(route->path.poses.back().x);
      goal->mutable_pose()->mutable_position()->set_y(route->path.poses.back().y);
      goal->mutable_pose()->mutable_position()->set_z(0.12);
      goal->mutable_scale()->set_x(0.18);
      goal->mutable_scale()->set_y(0.18);
      goal->mutable_scale()->set_z(0.18);
      goal->mutable_color()->set_r(route->goal_adjusted ? 0.98F : 1.0F);
      goal->mutable_color()->set_g(route->goal_adjusted ? 0.38F : 0.72F);
      goal->mutable_color()->set_b(route->goal_adjusted ? 0.12F : 0.16F);
      goal->mutable_color()->set_a(0.95F);
    }
  }

  last_geometry_revision_ = graph.geometry_revision;
  last_route_signature_ = route_signature;
  last_publish_time_ = now;
  return writer_->Write(output);
}

bool PlannerVisualizer::Clear() {
  if (!writer_) {
    return false;
  }
  Markers output;
  output.add_markers()->set_action(Marker::DELETEALL);
  return writer_->Write(output);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
