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

#include "autonomy/planning/planner/far_planner/visualizer/planner_visualizer.hpp"

#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/polygon.hpp"
#include "autonomy/planning/planner/far_planner/route_protocol.hpp"
#include "autonomy/common/math/math_utils.hpp"
#include "autonomy/common/math/polygon2d.hpp"
#include "autonomy/common/math/vec2d.hpp"

#include <algorithm>
#include <cmath>
#include <unordered_map>
#include <utility>

#include <automsgs/msgs/time_utils.hpp>
#include <automsgs/msgs/visualization_msgs/marker.pb.h>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {
using Marker = automsgs::msgs::visualization_msgs::Marker;
using GraphNode = automsgs::msgs::geometry_msgs::Node;

double PolygonArea(const std::vector<autonomy::navigation::Pose2d>& polygon) {
  if (polygon.size() < 3) return 0.0;
  std::vector<autonomy::common::math::Vec2d> points;
  points.reserve(polygon.size());
  for (const auto& vertex : polygon) points.emplace_back(vertex.x, vertex.y);
  double twice = 0.0;
  for (std::size_t i = 1; i + 1 < points.size(); ++i) {
    twice += autonomy::common::math::CrossProd(points[0], points[i], points[i + 1]);
  }
  if (std::abs(twice) * 0.5 <= autonomy::common::math::kMathEpsilon) return 0.0;
  return autonomy::common::math::Polygon2d(points).area();
}

std::vector<autonomy::navigation::Pose2d> PolygonVertices(
    const automsgs::msgs::geometry_msgs::PolygonStamped& stamped) {
  std::vector<autonomy::navigation::Pose2d> vertices;
  vertices.reserve(static_cast<std::size_t>(stamped.polygon().points_size()));
  for (const auto& point : stamped.polygon().points()) {
    vertices.push_back({point.x(), point.y(), 0.0});
  }
  return vertices;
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

bool PlannerVisualizer::Publish(const automsgs::msgs::geometry_msgs::Graph& graph,
                                   const automsgs::msgs::visualization_msgs::PolygonArray& polygons,
                                   const std::optional<FarRoute>& route,
                                   const std::string& frame_id) {
  if (!writer_) {
    return false;
  }

  std::uint64_t route_signature = 0;
  if (route && route->success && route->path.poses_size() > 0) {
    const auto first = RouteProtocol::PathPose(route->path, 0);
    const auto last = RouteProtocol::PathPose(route->path, route->path.poses_size() - 1);
    route_signature = static_cast<std::uint64_t>(route->path.poses_size()) * 1315423911ULL;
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
  auto* nodes_covered = make_points("far_nodes_covered", 15, 0.10F, 0.95F, 0.55F);

  const auto append_point = [](Marker* marker, const GraphNode& node) {
    auto* point = marker->add_points();
    point->set_x(node.position().x());
    point->set_y(node.position().y());
    point->set_z(0.055);
  };
  std::unordered_map<std::uint32_t, const GraphNode*> nodes;
  for (const auto& node : graph.nodes()) {
    if (!std::isfinite(node.position().x()) || !std::isfinite(node.position().y())) {
      continue;
    }
    nodes[node.id()] = &node;
    Marker* target = nodes_other;
    if (node.is_navpoint()) target = nodes_navpoint;
    else if (node.is_frontier()) target = nodes_frontier;
    else if (node.freetype() == CONVEX) target = nodes_convex;
    else if (node.freetype() == CONCAVE) target = nodes_concave;
    else if (node.freetype() == PILLAR) target = nodes_pillar;
    append_point(target, node);
    if (node.is_covered()) append_point(nodes_covered, node);
  }

  auto* polygon_marker = AddMarker(output.add_markers(), frame, "far_planner_polygons", 10,
                             Marker::LINE_LIST);
  polygon_marker->mutable_scale()->set_x(0.012);
  polygon_marker->mutable_color()->set_r(0.10F);
  polygon_marker->mutable_color()->set_g(0.62F);
  polygon_marker->mutable_color()->set_b(0.95F);
  polygon_marker->mutable_color()->set_a(0.55F);
  polygon_marker->set_frame_locked(true);
  auto* pillars = AddMarker(output.add_markers(), frame, "far_planner_pillars", 11,
                            Marker::LINE_LIST);
  pillars->mutable_scale()->set_x(0.018);
  pillars->mutable_color()->set_r(0.88F);
  pillars->mutable_color()->set_g(0.22F);
  pillars->mutable_color()->set_b(0.90F);
  pillars->mutable_color()->set_a(0.75F);
  pillars->set_frame_locked(true);
  constexpr int kMaximumVisualizedPolygons = 300;
  for (int i = 0; i < polygons.polygons_size() && i < kMaximumVisualizedPolygons; ++i) {
    const auto vertices = PolygonVertices(polygons.polygons(i));
    if (vertices.size() < 3) continue;
    const std::uint32_t label = i < polygons.labels_size() ? polygons.labels(i) : 0;
    Marker* target = (label & kPolygonPillar) ? pillars : polygon_marker;
    for (std::size_t v = 0; v < vertices.size(); ++v) {
      const auto& a = vertices[v];
      const auto& b = vertices[(v + 1) % vertices.size()];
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
  const auto append_hull_point = [](Marker* marker, const autonomy::navigation::Pose2d& point,
                                    double z) {
    auto* vertex = marker->add_points();
    vertex->set_x(point.x);
    vertex->set_y(point.y);
    vertex->set_z(z);
  };
  for (int i = 0; i < polygons.polygons_size(); ++i) {
    const auto vertices = PolygonVertices(polygons.polygons(i));
    const std::uint32_t label = i < polygons.labels_size() ? polygons.labels(i) : 0;
    if ((label & (kPolygonHole | kPolygonRobotInside | kPolygonPillar)) ||
        vertices.size() < 3 || vertices.size() > 40) {
      continue;
    }
    const auto hull = Polygon::ConvexHull(vertices);
    if (hull.size() < 3) continue;
    const double polygon_area = PolygonArea(vertices);
    const double hull_area = PolygonArea(hull);
    if (hull_area > 2.0 ||
        (polygon_area > 1e-6 && hull_area > 2.5 * polygon_area + 0.25)) {
      continue;
    }
    for (std::size_t v = 0; v < hull.size(); ++v) {
      append_hull_point(hulls, hull[v], 0.015);
      append_hull_point(hulls, hull[(v + 1) % hull.size()], 0.015);
    }
    for (std::size_t v = 1; v + 1 < hull.size(); ++v) {
      append_hull_point(hull_fill, hull[0], 0.01);
      append_hull_point(hull_fill, hull[v], 0.01);
      append_hull_point(hull_fill, hull[v + 1], 0.01);
    }
  }

  auto* local_boundary = AddMarker(output.add_markers(), frame,
                                   "far_planner_local_boundary", 12,
                                   Marker::LINE_LIST);
  local_boundary->mutable_scale()->set_x(0.03);
  local_boundary->mutable_color()->set_r(0.20F);
  local_boundary->mutable_color()->set_g(0.90F);
  local_boundary->mutable_color()->set_b(0.35F);
  local_boundary->mutable_color()->set_a(0.80F);
  local_boundary->set_frame_locked(true);
  if (route && route->success && route->path.poses_size() > 0) {
    constexpr double kLocalBoundaryRange = 5.0;
    const auto origin = RouteProtocol::PathPose(route->path, 0);
    for (int i = 0; i < polygons.polygons_size(); ++i) {
      const auto vertices = PolygonVertices(polygons.polygons(i));
      if (vertices.size() < 3) continue;
      for (std::size_t v = 0; v < vertices.size(); ++v) {
        const auto& a = vertices[v];
        const auto& b = vertices[(v + 1) % vertices.size()];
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

  constexpr std::size_t kMaximumVisualizedEdges = 1500;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> unique_edges;
  for (const auto& node : graph.nodes()) {
    for (const auto cid : node.connect_nodes()) {
      if (node.id() < cid) unique_edges.emplace_back(node.id(), cid);
    }
  }
  const std::size_t edge_stride = std::max<std::size_t>(
      1, (unique_edges.size() + kMaximumVisualizedEdges - 1) /
             kMaximumVisualizedEdges);
  std::size_t valid_edge_index = 0;
  for (const auto& edge : unique_edges) {
    const auto first = nodes.find(edge.first);
    const auto second = nodes.find(edge.second);
    if (first == nodes.end() || second == nodes.end()) {
      continue;
    }
    if ((valid_edge_index++ % edge_stride) != 0) {
      continue;
    }
    const auto& a = first->second->position();
    const auto& b = second->second->position();
    if (!std::isfinite(a.x()) || !std::isfinite(a.y()) ||
        !std::isfinite(b.x()) || !std::isfinite(b.y())) {
      continue;
    }
    auto* point = edges->add_points();
    point->set_x(a.x());
    point->set_y(a.y());
    point->set_z(0.05);
    point = edges->add_points();
    point->set_x(b.x());
    point->set_y(b.y());
    point->set_z(0.05);
  }

  if (route && (route->success || route->attempted) && route->path.poses_size() >= 2) {
    auto* path = AddMarker(output.add_markers(), frame, "far_route", 3,
                           Marker::LINE_STRIP);
    path->mutable_scale()->set_x(0.095);
    const bool attempted_only = route->attempted && !route->success;
    path->mutable_color()->set_r(attempted_only ? 0.95F : 0.18F);
    path->mutable_color()->set_g(attempted_only ? 0.55F : 0.30F);
    path->mutable_color()->set_b(attempted_only ? 0.12F : 0.96F);
    path->mutable_color()->set_a(attempted_only ? 0.85F : 0.96F);
    path->set_frame_locked(true);
    for (const auto& pose : route->path.poses()) {
      const auto& p = pose.pose().position();
      if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
        continue;
      }
      auto* point = path->add_points();
      point->set_x(p.x());
      point->set_y(p.y());
      point->set_z(0.105);
    }
    if (path->points_size() >= 2) {
      const auto start_pose = RouteProtocol::PathPose(route->path, 0);
      const auto goal_pose = RouteProtocol::PathPose(route->path, route->path.poses_size() - 1);
      auto* start = AddMarker(output.add_markers(), frame, "far_start", 4,
                              Marker::SPHERE);
      start->mutable_pose()->mutable_position()->set_x(start_pose.x);
      start->mutable_pose()->mutable_position()->set_y(start_pose.y);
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
      goal->mutable_pose()->mutable_position()->set_x(goal_pose.x);
      goal->mutable_pose()->mutable_position()->set_y(goal_pose.y);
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

  last_geometry_revision_ = static_cast<std::uint64_t>(graph.nodes_size());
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
