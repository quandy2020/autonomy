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
 * @file dp_visualizer.cpp
 * @brief Original FAR marker assembly for graph, contour, and path debug views.
 */

#include "autonomy/planning/planner/far_planner/visualizer/dp_visualizer.hpp"

#include <automsgs/msgs/geometry_msgs/point.pb.h>
#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>

#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

using Marker = automsgs::msgs::visualization_msgs::Marker;

void AddPoint(Marker& marker, const Point3D& point) {
    *marker.add_points() = CloudConvert::ToGeometryPoint(point);
}

void AddSegment(Marker& marker, const Point3D& start, const Point3D& end) {
    AddPoint(marker, start);
    AddPoint(marker, end);
}

void DrawSurfaceDirections(const Point3D& position, NodeFreeDirection free_direction,
                           const std::pair<Point3D, Point3D>& surface_directions, Marker& line_marker,
                           Marker* helper_marker) {
    if (free_direction == NodeFreeDirection::PILLAR) return;
    const float ratio = PlannerContext::Active().visualization_ratio;
    const Point3D first_end = position + surface_directions.first * ratio;
    const Point3D second_end = position + surface_directions.second * ratio;
    AddSegment(line_marker, position, first_end);
    AddSegment(line_marker, position, second_end);
    if (helper_marker != nullptr) {
        AddPoint(*helper_marker, first_end);
        AddPoint(*helper_marker, second_end);
    }
}

}  // namespace

void DPVisualizer::Initialize() {
    point_cloud_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
    marker_set_.clear();
}

void DPVisualizer::VisualizeNodes(const std::vector<NavigationNode::SharedPtr>& nodes,
                                  const std::string& marker_namespace, VizColor color, float scale,
                                  float alpha) {
    Marker marker;
    marker.set_type(Marker::SPHERE_LIST);
    SetMarker(color, marker_namespace, scale, alpha, marker);
    for (const auto& node : nodes) {
        if (node == nullptr) continue;
        AddPoint(marker, node->position);
    }
    InsertMarker(marker);
}

void DPVisualizer::VisualizePoint(const Point3D& point, const std::string& marker_namespace,
                                  VizColor color, float scale, float alpha) {
    Marker marker;
    marker.set_type(Marker::SPHERE);
    SetMarker(color, marker_namespace, scale, alpha, marker);
    marker.mutable_pose()->mutable_position()->set_x(point.x());
    marker.mutable_pose()->mutable_position()->set_y(point.y());
    marker.mutable_pose()->mutable_position()->set_z(point.z());
    InsertMarker(marker);
}

void DPVisualizer::VisualizePath(const std::vector<NavigationNode::SharedPtr>& global_path,
                                 bool is_free_nav) {
    Marker marker;
    marker.set_type(Marker::LINE_STRIP);
    SetMarker(is_free_nav ? VizColor::kGreen : VizColor::kBlue, "global_path", 0.75f, 0.9f, marker);
    for (const auto& node : global_path) {
        if (node == nullptr) continue;
        AddPoint(marker, node->position);
    }
    InsertMarker(marker);
}

void DPVisualizer::VisualizeViewpointExtend(const NavigationNode::SharedPtr& origin_node,
                                            const Point3D& extend_point) {
    if (origin_node == nullptr) return;
    Marker origin_marker, extend_marker, ray_marker, direction_marker;
    origin_marker.set_type(Marker::SPHERE_LIST);
    extend_marker.set_type(Marker::SPHERE_LIST);
    ray_marker.set_type(Marker::LINE_LIST);
    direction_marker.set_type(Marker::LINE_LIST);
    SetMarker(VizColor::kEmerald, "origin_viewpoint", 0.7f, 0.5f, origin_marker);
    SetMarker(VizColor::kRed, "extend_viewpoint", 0.7f, 0.5f, extend_marker);
    SetMarker(VizColor::kYellow, "raytracing_line", 0.3f, 0.5f, ray_marker);
    SetMarker(VizColor::kMagenta, "corner_direct", 0.15f, 0.75f, direction_marker);
    AddPoint(origin_marker, origin_node->position);
    AddPoint(extend_marker, extend_point);
    AddSegment(ray_marker, origin_node->position, extend_point);
    DrawSurfaceDirections(origin_node->position, origin_node->free_direction,
                          origin_node->surface_directions, direction_marker, nullptr);
    InsertMarker(origin_marker);
    InsertMarker(extend_marker);
    InsertMarker(ray_marker);
    InsertMarker(direction_marker);
}

void DPVisualizer::VisualizeGlobalPolygons(
    const std::vector<std::pair<Point3D, Point3D>>& contour_pairs,
    const std::vector<std::pair<Point3D, Point3D>>& unmatched_pairs) {
    Marker contour_marker, unmatched_marker;
    contour_marker.set_type(Marker::LINE_LIST);
    unmatched_marker.set_type(Marker::LINE_LIST);
    SetMarker(VizColor::kOrange, "global_contour", 0.2f, 0.5f, contour_marker);
    SetMarker(VizColor::kYellow, "unmatched_contour", 0.15f, 0.5f, unmatched_marker);
    for (const auto& segment : contour_pairs) {
        AddSegment(contour_marker, segment.first, segment.second);
    }
    for (const auto& segment : unmatched_pairs) {
        AddSegment(unmatched_marker, segment.first, segment.second);
    }
    InsertMarker(contour_marker);
    InsertMarker(unmatched_marker);
}

void DPVisualizer::VisualizeContourGraph(const std::vector<ContourNode::SharedPtr>& contour_graph) {
    Marker vertex_marker, matched_marker, necessary_marker, contour_marker, surface_marker,
        helper_marker;
    vertex_marker.set_type(Marker::SPHERE_LIST);
    matched_marker.set_type(Marker::SPHERE_LIST);
    necessary_marker.set_type(Marker::SPHERE_LIST);
    contour_marker.set_type(Marker::LINE_LIST);
    surface_marker.set_type(Marker::LINE_LIST);
    helper_marker.set_type(Marker::CUBE_LIST);
    SetMarker(VizColor::kEmerald, "polygon_vertex", 0.5f, 0.5f, vertex_marker);
    SetMarker(VizColor::kRed, "matched_vertex", 0.5f, 0.5f, matched_marker);
    SetMarker(VizColor::kGreen, "necessary_vertex", 0.5f, 0.5f, necessary_marker);
    SetMarker(VizColor::kMagenta, "contour", 0.1f, 0.25f, contour_marker);
    SetMarker(VizColor::kBlue, "vertex_angle", 0.15f, 0.75f, surface_marker);
    SetMarker(VizColor::kBlue, "angle_direct", 0.25f, 0.75f, helper_marker);

    for (const auto& node : contour_graph) {
        if (node == nullptr) continue;
        AddPoint(vertex_marker, node->position);
        if (node->is_global_match) AddPoint(matched_marker, node->position);
        if (node->is_contour_necessary) AddPoint(necessary_marker, node->position);
        if (node->front != nullptr && node->back != nullptr) {
            AddSegment(contour_marker, node->position, node->front->position);
            AddSegment(contour_marker, node->position, node->back->position);
        }
        DrawSurfaceDirections(node->position, node->free_direction, node->surface_directions,
                              surface_marker, &helper_marker);
    }
    InsertMarker(vertex_marker);
    InsertMarker(matched_marker);
    InsertMarker(necessary_marker);
    InsertMarker(contour_marker);
    InsertMarker(surface_marker);
    InsertMarker(helper_marker);
}

void DPVisualizer::VisualizeGraph(const std::vector<NavigationNode::SharedPtr>& graph) {
    Marker nav_marker, unfinished_marker, near_marker, covered_marker, internav_marker,
        frontier_marker, boundary_marker, edge_marker, visual_edge_marker, contour_edge_marker,
        free_edge_marker, odometry_edge_marker, goal_edge_marker, trajectory_edge_marker,
        surface_marker, align_marker, helper_marker, boundary_edge_marker;
    nav_marker.set_type(Marker::SPHERE_LIST);
    unfinished_marker.set_type(Marker::SPHERE_LIST);
    near_marker.set_type(Marker::SPHERE_LIST);
    covered_marker.set_type(Marker::SPHERE_LIST);
    internav_marker.set_type(Marker::SPHERE_LIST);
    boundary_marker.set_type(Marker::SPHERE_LIST);
    frontier_marker.set_type(Marker::SPHERE_LIST);
    align_marker.set_type(Marker::LINE_LIST);
    edge_marker.set_type(Marker::LINE_LIST);
    visual_edge_marker.set_type(Marker::LINE_LIST);
    free_edge_marker.set_type(Marker::LINE_LIST);
    contour_edge_marker.set_type(Marker::LINE_LIST);
    odometry_edge_marker.set_type(Marker::LINE_LIST);
    goal_edge_marker.set_type(Marker::LINE_LIST);
    trajectory_edge_marker.set_type(Marker::LINE_LIST);
    boundary_edge_marker.set_type(Marker::LINE_LIST);
    surface_marker.set_type(Marker::LINE_LIST);
    helper_marker.set_type(Marker::CUBE_LIST);
    SetMarker(VizColor::kWhite, "global_vertex", 0.5f, 0.5f, nav_marker);
    SetMarker(VizColor::kRed, "updating_vertex", 0.5f, 0.8f, unfinished_marker);
    SetMarker(VizColor::kMagenta, "localrange_vertex", 0.5f, 0.8f, near_marker);
    SetMarker(VizColor::kBlue, "freespace_vertex", 0.5f, 0.8f, covered_marker);
    SetMarker(VizColor::kYellow, "trajectory_vertex", 0.5f, 0.8f, internav_marker);
    SetMarker(VizColor::kGreen, "boundary_vertex", 0.5f, 0.8f, boundary_marker);
    SetMarker(VizColor::kOrange, "frontier_vertex", 0.5f, 0.8f, frontier_marker);
    SetMarker(VizColor::kWhite, "global_vgraph", 0.1f, 0.2f, edge_marker);
    SetMarker(VizColor::kEmerald, "freespace_vgraph", 0.1f, 0.25f, free_edge_marker);
    SetMarker(VizColor::kEmerald, "visibility_edge", 0.1f, 0.25f, visual_edge_marker);
    SetMarker(VizColor::kRed, "polygon_edge", 0.15f, 0.25f, contour_edge_marker);
    SetMarker(VizColor::kOrange, "boundary_edge", 0.2f, 0.25f, boundary_edge_marker);
    SetMarker(VizColor::kOrange, "odom_edge", 0.1f, 0.15f, odometry_edge_marker);
    SetMarker(VizColor::kYellow, "to_goal_edge", 0.1f, 0.15f, goal_edge_marker);
    SetMarker(VizColor::kGreen, "trajectory_edge", 0.1f, 0.5f, trajectory_edge_marker);
    SetMarker(VizColor::kYellow, "vertex_angle", 0.15f, 0.75f, surface_marker);
    SetMarker(VizColor::kYellow, "angle_direct", 0.25f, 0.75f, helper_marker);
    SetMarker(VizColor::kYellow, "vertices_matches", 0.1f, 0.75f, align_marker);

    for (const auto& node : graph) {
        if (node == nullptr) continue;
        AddPoint(nav_marker, node->position);
        if (!node->is_finalized) AddPoint(unfinished_marker, node->position);
        if (node->is_navigation_point) AddPoint(internav_marker, node->position);
        if (node->is_near_node) AddPoint(near_marker, node->position);
        if (node->is_covered) AddPoint(covered_marker, node->position);
        if (node->is_frontier) AddPoint(frontier_marker, node->position);
        if (node->is_boundary) AddPoint(boundary_marker, node->position);

        for (const auto& neighbor : node->connected_nodes) {
            if (node->is_boundary && neighbor->is_boundary &&
                node->invalid_boundary.find(neighbor->id) != node->invalid_boundary.end()) {
                continue;
            }
            AddSegment(edge_marker, node->position, neighbor->position);
        }
        for (const auto& neighbor : node->polygon_connections) {
            if (node->IsOutsideGoal() || neighbor->IsOutsideGoal()) {
                AddSegment(goal_edge_marker, node->position, neighbor->position);
            } else if (node->is_odometry || neighbor->is_odometry) {
                AddSegment(odometry_edge_marker, node->position, neighbor->position);
            } else {
                AddSegment(visual_edge_marker, node->position, neighbor->position);
                if (node->is_covered && neighbor->is_covered) {
                    AddSegment(free_edge_marker, node->position, neighbor->position);
                }
            }
        }
        for (const auto& neighbor : node->contour_connections) {
            AddSegment(contour_edge_marker, node->position, neighbor->position);
            if (node->is_boundary && neighbor->is_boundary) {
                AddSegment(boundary_edge_marker, node->position, neighbor->position);
            }
        }
        if (node->is_navigation_point) {
            for (const auto& neighbor : node->trajectory_connections) {
                AddSegment(trajectory_edge_marker, node->position, neighbor->position);
            }
        }
        DrawSurfaceDirections(node->position, node->free_direction, node->surface_directions,
                              surface_marker, &helper_marker);
        if (!node->is_odometry && node->is_contour_match && node->contour_node != nullptr) {
            AddSegment(align_marker, node->contour_node->position, node->position);
        }
    }

    InsertMarker(nav_marker);
    InsertMarker(unfinished_marker);
    InsertMarker(near_marker);
    InsertMarker(covered_marker);
    InsertMarker(frontier_marker);
    InsertMarker(internav_marker);
    InsertMarker(boundary_marker);
    InsertMarker(edge_marker);
    InsertMarker(visual_edge_marker);
    InsertMarker(free_edge_marker);
    InsertMarker(goal_edge_marker);
    InsertMarker(contour_edge_marker);
    InsertMarker(boundary_edge_marker);
    InsertMarker(odometry_edge_marker);
    InsertMarker(trajectory_edge_marker);
    InsertMarker(surface_marker);
    InsertMarker(helper_marker);
    InsertMarker(align_marker);
}

void DPVisualizer::VisualizeMapGrids(const std::vector<Point3D>& neighbor_centers,
                                     const std::vector<Point3D>& occupancy_centers, float cell_length,
                                     float cell_height) {
    Marker neighbor_marker, occupancy_marker;
    neighbor_marker.set_type(Marker::CUBE_LIST);
    occupancy_marker.set_type(Marker::CUBE_LIST);
    const float scale = cell_length / PlannerContext::Active().visualization_ratio;
    SetMarker(VizColor::kGreen, "neighbor_grids", scale, 0.3f, neighbor_marker);
    SetMarker(VizColor::kRed, "occupancy_grids", scale, 0.2f, occupancy_marker);
    neighbor_marker.mutable_scale()->set_z(cell_height);
    occupancy_marker.mutable_scale()->set_z(cell_height);
    for (const auto& center : neighbor_centers) AddPoint(neighbor_marker, center);
    for (const auto& center : occupancy_centers) AddPoint(occupancy_marker, center);
    InsertMarker(neighbor_marker);
    InsertMarker(occupancy_marker);
}

void DPVisualizer::SetMarker(VizColor color, const std::string& marker_namespace, float scale,
                             float alpha, Marker& marker, float scale_ratio) {
    marker.mutable_header()->set_frame_id(PlannerContext::Active().world_frame_id);
    marker.set_id(0);
    marker.set_ns(marker_namespace);
    marker.set_action(Marker::ADD);
    const float scaled = scale * scale_ratio;
    marker.mutable_scale()->set_x(scaled);
    marker.mutable_scale()->set_y(scaled);
    marker.mutable_scale()->set_z(scaled);
    marker.mutable_pose()->mutable_orientation()->set_w(1.0);
    SetColor(color, alpha, marker);
}

void DPVisualizer::VisualizePointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud) {
    if (!cloud) return;
    automsgs::msgs::sensor_msgs::PointCloud2 message;
    CloudConvert::CloudToMessage(*cloud, &message, PlannerContext::Active().world_frame_id);
}

void DPVisualizer::SetColor(VizColor color, float alpha, Marker& marker) {
    auto* rgb = marker.mutable_color();
    rgb->set_a(alpha);
    switch (color) {
        case VizColor::kRed:
            rgb->set_r(1.0f);
            rgb->set_g(0.f);
            rgb->set_b(0.f);
            break;
        case VizColor::kOrange:
            rgb->set_r(1.0f);
            rgb->set_g(0.45f);
            rgb->set_b(0.1f);
            break;
        case VizColor::kBlack:
            rgb->set_r(0.1f);
            rgb->set_g(0.1f);
            rgb->set_b(0.1f);
            break;
        case VizColor::kYellow:
            rgb->set_r(0.9f);
            rgb->set_g(0.9f);
            rgb->set_b(0.1f);
            break;
        case VizColor::kBlue:
            rgb->set_r(0.1f);
            rgb->set_g(0.1f);
            rgb->set_b(1.0f);
            break;
        case VizColor::kGreen:
            rgb->set_r(0.f);
            rgb->set_g(0.9f);
            rgb->set_b(0.f);
            break;
        case VizColor::kEmerald:
            rgb->set_r(0.f);
            rgb->set_g(0.9f);
            rgb->set_b(0.9f);
            break;
        case VizColor::kWhite:
            rgb->set_r(0.9f);
            rgb->set_g(0.9f);
            rgb->set_b(0.9f);
            break;
        case VizColor::kMagenta:
            rgb->set_r(0.9f);
            rgb->set_g(0.f);
            rgb->set_b(0.9f);
            break;
        case VizColor::kPurple:
            rgb->set_r(0.5f);
            rgb->set_g(0.f);
            rgb->set_b(0.5f);
            break;
    }
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
