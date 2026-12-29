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
 * @file contour_graph.cpp
 * @brief Contour polygons, vertex matching, and free-space connection tests
 *        (implementation).
 */

#include "autonomy/planning/planner/far_planner/contour/contour_graph.hpp"

#include <cmath>

#include "autonomy/common/math/vec2d.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

std::vector<ContourNode::SharedPtr> ContourGraph::polygon_contour_nodes;
std::vector<ContourNode::SharedPtr> ContourGraph::contour_graph;
std::vector<Polygon::SharedPtr> ContourGraph::contour_polygons;
std::vector<std::pair<Point3D, Point3D>> ContourGraph::global_contour;
std::vector<std::pair<Point3D, Point3D>> ContourGraph::unmatched_contour;
std::vector<std::pair<Point3D, Point3D>> ContourGraph::inactive_contour;
std::vector<std::pair<Point3D, Point3D>> ContourGraph::boundary_contour;
std::vector<std::pair<Point3D, Point3D>> ContourGraph::local_boundary;
std::unordered_set<std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>,
                   NavigationEdgeHash>
    ContourGraph::global_contour_set_;
std::unordered_set<std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>,
                   NavigationEdgeHash>
    ContourGraph::boundary_contour_set_;

void ContourGraph::Initialize(float pillar_perimeter) {
    pillar_perimeter_ = pillar_perimeter;
    ContourGraph::contour_graph.clear();
    ContourGraph::contour_polygons.clear();
    constexpr float kPi = 3.14159265358979323846f;
    align_angle_cosine_ =
        std::cos(kPi - PlannerContext::Active().accept_alignment / 2.0f);
    is_robot_inside_polygon_ = false;
    ContourGraph::global_contour_set_.clear();
    ContourGraph::boundary_contour_set_.clear();
}

void ContourGraph::UpdateContourGraph(
    const NavigationNode::SharedPtr& odometry_node,
    const std::vector<std::vector<Point3D>>& filtered_contours) {
    odometry_node_ = odometry_node;
    ClearContourGraph();
    for (const auto& polygon_points : filtered_contours) {
        Polygon::SharedPtr new_polygon = nullptr;
        CreatePolygon(polygon_points, new_polygon);
        AddPolygonToContourPolygons(new_polygon);
    }
    UpdateOdometryFreePosition(odometry_node_,
                               PlannerContext::Active().free_odometry_position);
    for (const auto& polygon : ContourGraph::contour_polygons) {
        polygon->is_robot_inside = Geometry::PointInsidePolygon(
            polygon->vertices, PlannerContext::Active().free_odometry_position);
        ContourNode::SharedPtr new_contour_node = nullptr;
        if (polygon->is_pillar) {
            const Point3D mean_point = Geometry::AveragePoints(polygon->vertices);
            CreateContourNode(mean_point, new_contour_node, polygon, true);
            AddContourNodeToGraph(new_contour_node);
        } else {
            std::vector<ContourNode::SharedPtr> contour_nodes;
            const int vertex_count = static_cast<int>(polygon->vertices.size());
            for (int index = 0; index < vertex_count; index++) {
                CreateContourNode(polygon->vertices[index], new_contour_node, polygon,
                                  false);
                contour_nodes.push_back(new_contour_node);
            }
            for (int index = 0; index < vertex_count; index++) {
                int reference_index = Geometry::WrapIndex(index - 1, vertex_count);
                contour_nodes[index]->front = contour_nodes[reference_index];
                reference_index = Geometry::WrapIndex(index + 1, vertex_count);
                contour_nodes[index]->back = contour_nodes[reference_index];
                AddContourNodeToGraph(contour_nodes[index]);
            }
            if (!contour_nodes.empty()) {
                ContourGraph::polygon_contour_nodes.push_back(contour_nodes.front());
            }
        }
    }
    AnalyzeSurfaceAngleAndConvexity(ContourGraph::contour_graph);
}

void ContourGraph::MatchContourWithNavigationGraph(
    const std::vector<NavigationNode::SharedPtr>& global_nodes,
    const std::vector<NavigationNode::SharedPtr>& near_nodes,
    std::vector<ContourNode::SharedPtr>& new_convex_vertices) {
    for (const auto& node : global_nodes) {
        node->is_contour_match = false;
        node->contour_node = nullptr;
    }
    for (const auto& contour_node : ContourGraph::contour_graph) {
        contour_node->is_global_match = false;
        contour_node->navigation_node_id = 0;
        if (contour_node->free_direction != NodeFreeDirection::UNKNOWN) {
            const NavigationNode::SharedPtr matched_node =
                NearestNavigationNodeForContourNode(contour_node, near_nodes);
            if (matched_node != nullptr &&
                IsContourMatchLineFreePolygon(contour_node, matched_node, false)) {
                MatchContourNodeWithNavigationNode(contour_node, matched_node);
            }
        }
    }
    CheckPolygonEnclosure();
    new_convex_vertices.clear();
    for (const auto& contour_node : ContourGraph::contour_graph) {
        if (!contour_node->is_global_match &&
            contour_node->free_direction != NodeFreeDirection::UNKNOWN) {
            if (contour_node->free_direction != NodeFreeDirection::PILLAR) {
                const float dot_value = contour_node->surface_directions.first *
                                        contour_node->surface_directions.second;
                if (dot_value < align_angle_cosine_) {
                    continue;
                }
            }
            new_convex_vertices.push_back(contour_node);
        }
    }
}

bool ContourGraph::IsNavigationNodesConnectFreePolygon(
    const NavigationNode::SharedPtr& first_node,
    const NavigationNode::SharedPtr& second_node) {
    if (first_node->is_navigation_point || second_node->is_navigation_point) {
        const float clearance = PlannerContext::Active().navigation_clearance_distance;
        if ((first_node->position - second_node->position).SquaredNorm() <
            clearance * clearance) {
            return true;
        }
    }
    const bool is_global_check =
        NeedsGlobalCheck(first_node->position, second_node->position);
    ConnectPair connect_edge =
        ReprojectEdge(first_node, second_node,
                      PlannerContext::Active().project_distance, is_global_check);
    if (first_node->is_odometry) {
        connect_edge.start_point =
            cv::Point2f(PlannerContext::Active().free_odometry_position.x(),
                        PlannerContext::Active().free_odometry_position.y());
    } else if (second_node->is_odometry) {
        connect_edge.end_point =
            cv::Point2f(PlannerContext::Active().free_odometry_position.x(),
                        PlannerContext::Active().free_odometry_position.y());
    }
    ConnectPair boundary_edge = connect_edge;
    const HeightPair height_pair(first_node->position, second_node->position);
    if (!first_node->is_boundary) {
        boundary_edge.start_point =
            cv::Point2f(first_node->position.x(), first_node->position.y());
    }
    if (!second_node->is_boundary) {
        boundary_edge.end_point =
            cv::Point2f(second_node->position.x(), second_node->position.y());
    }
    return IsPointsConnectFreePolygon(connect_edge, boundary_edge, height_pair,
                                      is_global_check);
}

bool ContourGraph::ArePointsConnectFreePolygon(const Point3D& first,
                                               const Point3D& second) {
    const bool is_global_check = NeedsGlobalCheck(first, second);
    const ConnectPair original_edge(first, second);
    const ConnectPair connect_edge = original_edge;
    const HeightPair height_pair(first, second);
    return IsPointsConnectFreePolygon(connect_edge, original_edge, height_pair,
                                      is_global_check);
}

bool ContourGraph::IsEdgeCollideBoundary(const Point3D& first, const Point3D& second) {
    if (ContourGraph::boundary_contour.empty()) {
        return false;
    }
    const auto edge = ToLineSegment(ConnectPair(first, second));
    for (const auto& contour : ContourGraph::boundary_contour) {
        if (IsEdgeCollideSegment(contour, edge)) {
            return true;
        }
    }
    return false;
}

bool ContourGraph::IsNavigationToGoalConnectFreePolygon(
    const NavigationNode::SharedPtr& node, const NavigationNode::SharedPtr& goal) {
    const float clearance = PlannerContext::Active().navigation_clearance_distance;
    if ((node->position - goal->position).SquaredNorm() < clearance * clearance) {
        return true;
    }
    HeightPair height_pair(node->position, goal->position);
    bool is_global_check = NeedsGlobalCheck(node->position, goal->position);
    if (PlannerContext::Active().is_multi_layer) {
        if (!NodeQuery::IsAtSameLayer(node, goal) && !node->is_frontier) {
            return false;
        }
        height_pair = HeightPair(goal->position.z(), goal->position.z());
        is_global_check = true;
    }
    const ConnectPair connect_edge = ReprojectEdge(
        node, goal, PlannerContext::Active().project_distance, is_global_check);
    ConnectPair boundary_edge = connect_edge;
    if (!node->is_boundary) {
        boundary_edge.start_point =
            cv::Point2f(node->position.x(), node->position.y());
    }
    if (!goal->is_boundary) {
        boundary_edge.end_point = cv::Point2f(goal->position.x(), goal->position.y());
    }
    return IsPointsConnectFreePolygon(connect_edge, boundary_edge, height_pair,
                                      is_global_check);
}

bool ContourGraph::IsContourMatchLineFreePolygon(
    const ContourNode::SharedPtr& matched_contour_node,
    const NavigationNode::SharedPtr& matched_navigation_node, bool is_global_check) {
    const float clearance = PlannerContext::Active().navigation_clearance_distance;
    if ((matched_contour_node->position - matched_navigation_node->position)
            .SquaredNorm() < clearance * clearance) {
        return true;
    }
    const HeightPair height_pair(matched_contour_node->position,
                                 matched_navigation_node->position);
    const ConnectPair boundary_edge(matched_contour_node->position,
                                    matched_navigation_node->position);
    const ConnectPair connect_edge =
        ReprojectEdge(matched_contour_node, matched_navigation_node,
                      PlannerContext::Active().project_distance);
    return IsPointsConnectFreePolygon(connect_edge, boundary_edge, height_pair,
                                      is_global_check);
}

bool ContourGraph::IsPointsConnectFreePolygon(const ConnectPair& connect_edge,
                                              const ConnectPair& boundary_edge,
                                              const HeightPair height_pair,
                                              bool is_global_check) {
    const auto connect_segment = ToLineSegment(connect_edge);
    const auto boundary_segment = ToLineSegment(boundary_edge);
    for (const auto& contour : ContourGraph::boundary_contour) {
        if (!IsEdgeOverlapInHeight(height_pair,
                                   HeightPair(contour.first, contour.second))) {
            continue;
        }
        if (IsEdgeCollideSegment(contour, boundary_segment)) {
            return false;
        }
    }
    if (!is_global_check) {
        const Point3D center_point(
            (connect_edge.start_point.x + connect_edge.end_point.x) / 2.0f,
            (connect_edge.start_point.y + connect_edge.end_point.y) / 2.0f, 0.0f);
        for (const auto& polygon : ContourGraph::contour_polygons) {
            if (polygon->is_pillar) {
                continue;
            }
            if ((polygon->is_robot_inside !=
                 Geometry::PointInsidePolygon(polygon->vertices, center_point)) ||
                IsEdgeCollidePolygon(polygon->vertices, connect_segment)) {
                return false;
            }
        }
        for (const auto& contour : ContourGraph::unmatched_contour) {
            if (IsEdgeCollideSegment(contour, connect_segment)) {
                return false;
            }
        }
        for (const auto& contour : ContourGraph::inactive_contour) {
            if (IsEdgeCollideSegment(contour, connect_segment)) {
                return false;
            }
        }
    } else {
        for (const auto& contour : ContourGraph::global_contour) {
            if (!IsEdgeOverlapInHeight(height_pair,
                                       HeightPair(contour.first, contour.second))) {
                continue;
            }
            if (IsEdgeCollideSegment(contour, connect_segment)) {
                return false;
            }
        }
        for (const auto& polygon : ContourGraph::contour_polygons) {
            if (polygon->is_pillar) {
                continue;
            }
            if (IsEdgeCollidePolygon(polygon->vertices, connect_segment)) {
                return false;
            }
        }
    }
    return true;
}

bool ContourGraph::IsNavigationNodesConnectFromContour(
    const NavigationNode::SharedPtr& first_node,
    const NavigationNode::SharedPtr& second_node) {
    if (first_node->is_odometry || second_node->is_odometry) {
        return false;
    }
    const ContourNode::SharedPtr first_contour = first_node->contour_node;
    const ContourNode::SharedPtr second_contour = second_node->contour_node;
    if (first_contour == nullptr || second_contour == nullptr ||
        first_contour == second_contour) {
        return false;
    }
    return IsContourNodesConnectFromContour(first_contour, second_contour);
}

bool ContourGraph::IsContourNodesConnectFromContour(
    const ContourNode::SharedPtr& first_node,
    const ContourNode::SharedPtr& second_node) {
    if (first_node == second_node || first_node->polygon != second_node->polygon) {
        return false;
    }
    const auto connect_edge =
        ToLineSegment(ConnectPair(first_node->position, second_node->position));
    for (const auto& contour : ContourGraph::boundary_contour) {
        if (IsEdgeCollideSegment(contour, connect_edge)) {
            return false;
        }
    }
    ContourNode::SharedPtr next_contour_node = first_node->front;
    while (next_contour_node != nullptr && next_contour_node != first_node) {
        if (next_contour_node == second_node) {
            return true;
        }
        if (next_contour_node->is_global_match ||
            !Geometry::IsInCylinder(first_node->position, second_node->position,
                                    next_contour_node->position,
                                    PlannerContext::Active().near_distance, true)) {
            break;
        }
        next_contour_node = next_contour_node->front;
    }
    next_contour_node = first_node->back;
    while (next_contour_node != nullptr && next_contour_node != first_node) {
        if (next_contour_node == second_node) {
            return true;
        }
        if (next_contour_node->is_global_match ||
            !Geometry::IsInCylinder(first_node->position, second_node->position,
                                    next_contour_node->position,
                                    PlannerContext::Active().near_distance, true)) {
            break;
        }
        next_contour_node = next_contour_node->back;
    }
    return false;
}

ContourNode::SharedPtr ContourGraph::FirstMatchedContourNode(
    const ContourNode::SharedPtr& contour_node) {
    if (contour_node->is_global_match) {
        return contour_node;
    }
    ContourNode::SharedPtr current_contour_node = contour_node->front;
    while (current_contour_node != contour_node) {
        if (current_contour_node->is_global_match) {
            return current_contour_node;
        }
        current_contour_node = current_contour_node->front;
    }
    return nullptr;
}

NavigationNode::SharedPtr ContourGraph::MatchOutOfRangeNodeWithContourNode(
    const NavigationNode::SharedPtr& out_of_range_node,
    const std::vector<NavigationNode::SharedPtr>& near_nodes) {
    if (near_nodes.empty()) {
        return nullptr;
    }
    float min_distance = PlannerContext::Active().kInfinity;
    NavigationNode::SharedPtr min_matched_node = nullptr;
    for (const auto& node : near_nodes) {
        if (!node->is_contour_match) {
            continue;
        }
        ContourNode::SharedPtr matched_contour_node = nullptr;
        if (IsContourLineMatch(node, out_of_range_node, matched_contour_node)) {
            const float distance = Geometry::VerticalDistanceToPlanarLine(
                node->position, matched_contour_node->position,
                out_of_range_node->position);
            if (distance < min_distance) {
                min_distance = distance;
                min_matched_node = node;
            }
        }
    }
    if (min_distance < PlannerContext::Active().navigation_clearance_distance) {
        return min_matched_node;
    }
    return nullptr;
}

bool ContourGraph::IsContourLineMatch(
    const NavigationNode::SharedPtr& in_range_node,
    const NavigationNode::SharedPtr& out_of_range_node,
    ContourNode::SharedPtr& matched_contour_node) {
    const ContourNode::SharedPtr contour_node = in_range_node->contour_node;
    matched_contour_node = nullptr;
    if (contour_node == nullptr || contour_node->polygon->is_pillar) {
        return false;
    }
    constexpr float kLineMatchPercentage = 0.99f;
    const std::pair<Point3D, Point3D> first_line(in_range_node->position,
                                                 out_of_range_node->position);
    ContourNode::SharedPtr next_contour_node = contour_node->front;
    ContourNode::SharedPtr previous_contour_node = contour_node;
    while (!next_contour_node->is_global_match && next_contour_node != contour_node &&
           Geometry::IsInCylinder(contour_node->position, next_contour_node->position,
                                  previous_contour_node->position,
                                  PlannerContext::Active().near_distance, true)) {
        if (!NodeQuery::IsPointInMarginRange(next_contour_node->position) &&
            (contour_node->position - next_contour_node->position)
                    .SquaredPlanarNorm() >
                PlannerContext::Active().match_distance *
                    PlannerContext::Active().match_distance) {
            const std::pair<Point3D, Point3D> second_line(contour_node->position,
                                                          next_contour_node->position);
            if (Geometry::LineMatchPercentage(first_line, second_line) >
                kLineMatchPercentage) {
                if (IsContourMatchLineFreePolygon(next_contour_node, out_of_range_node,
                                                  true)) {
                    matched_contour_node = next_contour_node;
                    return true;
                }
            }
        }
        previous_contour_node = next_contour_node;
        next_contour_node = next_contour_node->front;
    }
    next_contour_node = contour_node->back;
    previous_contour_node = contour_node;
    while (!next_contour_node->is_global_match && next_contour_node != contour_node &&
           Geometry::IsInCylinder(contour_node->position, next_contour_node->position,
                                  previous_contour_node->position,
                                  PlannerContext::Active().near_distance, true)) {
        if (!NodeQuery::IsPointInMarginRange(next_contour_node->position) &&
            (contour_node->position - next_contour_node->position)
                    .SquaredPlanarNorm() >
                PlannerContext::Active().match_distance *
                    PlannerContext::Active().match_distance) {
            const std::pair<Point3D, Point3D> second_line(contour_node->position,
                                                          next_contour_node->position);
            if (Geometry::LineMatchPercentage(first_line, second_line) >
                kLineMatchPercentage) {
                if (IsContourMatchLineFreePolygon(next_contour_node, out_of_range_node,
                                                  true)) {
                    matched_contour_node = next_contour_node;
                    return true;
                }
            }
        }
        previous_contour_node = next_contour_node;
        next_contour_node = next_contour_node->back;
    }
    return false;
}

bool ContourGraph::IsContourNodesConnectWithinOrder(
    const ContourNode::SharedPtr& first_node,
    const ContourNode::SharedPtr& second_node,
    ContourNode::SharedPtr& block_vertex) {
    block_vertex = nullptr;
    if (first_node == second_node || first_node->polygon != second_node->polygon) {
        return false;
    }
    ContourNode::SharedPtr next_contour_node = first_node->front;
    while (next_contour_node != nullptr && next_contour_node != second_node) {
        if (!Geometry::IsInCylinder(first_node->position, second_node->position,
                                    next_contour_node->position,
                                    PlannerContext::Active().near_distance, true)) {
            block_vertex = next_contour_node;
            return false;
        }
        next_contour_node = next_contour_node->front;
    }
    return true;
}

void ContourGraph::CheckPolygonEnclosure() {
    for (const auto& contour_node : ContourGraph::polygon_contour_nodes) {
        if (contour_node->polygon->is_pillar) {
            continue;
        }
        const ContourNode::SharedPtr start_contour_node =
            FirstMatchedContourNode(contour_node);
        if (start_contour_node == nullptr) {
            continue;
        }
        ContourNode::SharedPtr previous_contour_node = start_contour_node;
        ContourNode::SharedPtr current_contour_node = start_contour_node->front;
        while (current_contour_node != start_contour_node) {
            if (!current_contour_node->is_global_match) {
                current_contour_node = current_contour_node->front;
                continue;
            }
            ContourNode::SharedPtr block_vertex = nullptr;
            if (!IsContourNodesConnectWithinOrder(previous_contour_node,
                                                  current_contour_node, block_vertex) &&
                block_vertex != nullptr) {
                if (block_vertex->is_ground_associated &&
                    NodeQuery::IsPointInMarginRange(block_vertex->position)) {
                    block_vertex->is_contour_necessary = true;
                }
            }
            previous_contour_node = current_contour_node;
            current_contour_node = current_contour_node->front;
        }
    }
}

void ContourGraph::CreateContourNode(const Point3D& position,
                                     ContourNode::SharedPtr& contour_node,
                                     const Polygon::SharedPtr& polygon,
                                     bool is_pillar) {
    contour_node = ContourNode::make_shared();
    contour_node->position = position;
    contour_node->front = nullptr;
    contour_node->back = nullptr;
    contour_node->is_global_match = false;
    contour_node->is_contour_necessary = false;
    contour_node->is_ground_associated = false;
    contour_node->navigation_node_id = 0;
    contour_node->polygon = polygon;
    contour_node->free_direction =
        is_pillar ? NodeFreeDirection::PILLAR : NodeFreeDirection::UNKNOWN;
    contour_node->connected_nodes.clear();
}

void ContourGraph::CreatePolygon(const std::vector<Point3D>& polygon_points,
                                 Polygon::SharedPtr& polygon) {
    polygon = Polygon::make_shared();
    polygon->vertices = polygon_points;
    polygon->is_robot_inside =
        Geometry::PointInsidePolygon(polygon_points, odometry_node_->position);
    float perimeter = 0.0f;
    polygon->is_pillar = IsPillarPolygon(polygon_points, perimeter);
    polygon->perimeter = perimeter;
}

NavigationNode::SharedPtr ContourGraph::NearestNavigationNodeForContourNode(
    const ContourNode::SharedPtr& contour_node,
    const std::vector<NavigationNode::SharedPtr>& near_nodes) {
    NavigationNode::SharedPtr nearest_node = nullptr;
    float min_planar_distance_squared = PlannerContext::Active().kInfinity;
    constexpr float kDirectionThreshold = 0.5f;
    for (const auto& node : near_nodes) {
        if (node->is_odometry || node->is_navigation_point || node->IsOutsideGoal() ||
            !IsWithinMatchHeight(contour_node, node)) {
            continue;
        }
        if ((node->free_direction == NodeFreeDirection::PILLAR &&
             contour_node->free_direction != NodeFreeDirection::PILLAR) ||
            (contour_node->free_direction == NodeFreeDirection::PILLAR &&
             node->free_direction != NodeFreeDirection::PILLAR)) {
            continue;
        }
        float distance_threshold = PlannerContext::Active().match_distance;
        float direction_score = 0.0f;
        if (contour_node->free_direction != NodeFreeDirection::PILLAR &&
            node->free_direction != NodeFreeDirection::UNKNOWN &&
            node->free_direction != NodeFreeDirection::PILLAR) {
            if (contour_node->free_direction == node->free_direction) {
                const Point3D first_topology =
                    SurfaceDirection::SurfaceTopologyDirection(node->surface_directions);
                const Point3D second_topology =
                    SurfaceDirection::SurfaceTopologyDirection(
                        contour_node->surface_directions);
                direction_score =
                    (first_topology * second_topology - kDirectionThreshold) /
                    (1.0f - kDirectionThreshold);
            }
        } else if (node->free_direction == NodeFreeDirection::PILLAR &&
                   contour_node->free_direction == NodeFreeDirection::PILLAR) {
            direction_score = 0.5f;
        }
        distance_threshold *= direction_score;
        const float planar_distance_squared =
            (node->position - contour_node->position).SquaredPlanarNorm();
        if (distance_threshold > 0.f &&
            planar_distance_squared < distance_threshold * distance_threshold &&
            planar_distance_squared < min_planar_distance_squared) {
            nearest_node = node;
            min_planar_distance_squared = planar_distance_squared;
        }
    }
    if (nearest_node != nullptr && nearest_node->is_contour_match) {
        const float previous_distance_squared =
            (nearest_node->position - nearest_node->contour_node->position)
                .SquaredPlanarNorm();
        if (min_planar_distance_squared < previous_distance_squared) {
            RemoveMatchWithNavigationNode(nearest_node);
        } else {
            nearest_node = nullptr;
        }
    }
    return nearest_node;
}

void ContourGraph::AnalyzeSurfaceAngleAndConvexity(
    const std::vector<ContourNode::SharedPtr>& contour_graph) {
    for (const auto& contour_node : contour_graph) {
        if (contour_node->free_direction == NodeFreeDirection::PILLAR ||
            contour_node->polygon->is_pillar) {
            contour_node->surface_directions = {Point3D(0, 0, -1), Point3D(0, 0, -1)};
            contour_node->polygon->is_pillar = true;
            contour_node->free_direction = NodeFreeDirection::PILLAR;
        } else {
            ContourNode::SharedPtr next_contour_node = contour_node->front;
            Point3D start_point = contour_node->position;
            Point3D end_point = next_contour_node->position;
            const float clearance_squared =
                PlannerContext::Active().navigation_clearance_distance *
                PlannerContext::Active().navigation_clearance_distance;
            float planar_distance_squared =
                (end_point - contour_node->position).SquaredPlanarNorm();
            while (next_contour_node != nullptr && next_contour_node != contour_node &&
                   planar_distance_squared < clearance_squared) {
                next_contour_node = next_contour_node->front;
                start_point = end_point;
                end_point = next_contour_node->position;
                planar_distance_squared =
                    (end_point - contour_node->position).SquaredPlanarNorm();
            }
            if (planar_distance_squared < clearance_squared) {
                contour_node->surface_directions = {Point3D(0, 0, -1),
                                                    Point3D(0, 0, -1)};
                contour_node->polygon->is_pillar = true;
                contour_node->free_direction = NodeFreeDirection::PILLAR;
                continue;
            }
            contour_node->surface_directions.first = Geometry::ContourSurfaceDirections(
                end_point, start_point, contour_node->position,
                PlannerContext::Active().navigation_clearance_distance);
            next_contour_node = contour_node->back;
            start_point = contour_node->position;
            end_point = next_contour_node->position;
            planar_distance_squared =
                (end_point - contour_node->position).SquaredPlanarNorm();
            while (next_contour_node != nullptr && next_contour_node != contour_node &&
                   planar_distance_squared < clearance_squared) {
                next_contour_node = next_contour_node->back;
                start_point = end_point;
                end_point = next_contour_node->position;
                planar_distance_squared =
                    (end_point - contour_node->position).SquaredPlanarNorm();
            }
            if (planar_distance_squared < clearance_squared) {
                contour_node->surface_directions = {Point3D(0, 0, -1),
                                                    Point3D(0, 0, -1)};
                contour_node->polygon->is_pillar = true;
                contour_node->free_direction = NodeFreeDirection::PILLAR;
                continue;
            }
            contour_node->surface_directions.second = Geometry::ContourSurfaceDirections(
                end_point, start_point, contour_node->position,
                PlannerContext::Active().navigation_clearance_distance);
        }
        AnalyzeConvexityOfContourNode(contour_node);
    }
}

bool ContourGraph::IsPillarPolygon(const std::vector<Point3D>& vertex_points,
                                   float& perimeter) {
    perimeter = 0.0f;
    if (vertex_points.size() < 3) {
        return true;
    }
    Point3D previous_point(vertex_points[0]);
    for (std::size_t i = 1; i < vertex_points.size(); i++) {
        perimeter += (vertex_points[i] - previous_point).PlanarNorm();
        previous_point = vertex_points[i];
    }
    return perimeter > pillar_perimeter_ ? false : true;
}

autonomy::common::math::LineSegment2d ContourGraph::ToLineSegment(
    const ConnectPair& edge) {
    return autonomy::common::math::LineSegment2d(
        autonomy::common::math::Vec2d(edge.start_point.x, edge.start_point.y),
        autonomy::common::math::Vec2d(edge.end_point.x, edge.end_point.y));
}

bool ContourGraph::IsEdgeCollideSegment(
    const std::pair<Point3D, Point3D>& line,
    const autonomy::common::math::LineSegment2d& edge) {
    const autonomy::common::math::LineSegment2d contour_edge(
        autonomy::common::math::Vec2d(line.first.x(), line.first.y()),
        autonomy::common::math::Vec2d(line.second.x(), line.second.y()));
    return contour_edge.HasIntersect(edge);
}

bool ContourGraph::IsEdgeCollidePolygon(
    const std::vector<Point3D>& polygon,
    const autonomy::common::math::LineSegment2d& edge) {
    const int vertex_count = static_cast<int>(polygon.size());
    if (vertex_count < 3) {
        AERROR << "Poly vertex size less than 3.";
    }
    for (int i = 0; i < vertex_count; i++) {
        const std::pair<Point3D, Point3D> line(
            polygon[i], polygon[Geometry::WrapIndex(i + 1, vertex_count)]);
        if (IsEdgeCollideSegment(line, edge)) {
            return true;
        }
    }
    return false;
}

void ContourGraph::AnalyzeConvexityOfContourNode(
    const ContourNode::SharedPtr& contour_node) {
    if (contour_node->surface_directions.first == Point3D(0, 0, -1) ||
        contour_node->surface_directions.second == Point3D(0, 0, -1) ||
        contour_node->polygon->is_pillar) {
        contour_node->surface_directions.first = Point3D(0, 0, -1);
        contour_node->surface_directions.second == Point3D(0, 0, -1);
        contour_node->polygon->is_pillar = true;
        contour_node->free_direction = NodeFreeDirection::PILLAR;
        return;
    }
    bool is_wall = false;
    const Point3D topology_direction = SurfaceDirection::SurfaceTopologyDirection(
        contour_node->surface_directions, is_wall);
    if (is_wall) {
        contour_node->free_direction = NodeFreeDirection::UNKNOWN;
        return;
    }
    const Point3D evaluation_point =
        contour_node->position +
        topology_direction * PlannerContext::Active().leaf_size;
    if (Geometry::IsConvexPoint(contour_node->polygon, evaluation_point)) {
        contour_node->free_direction = NodeFreeDirection::CONVEX;
    } else {
        contour_node->free_direction = NodeFreeDirection::CONCAVE;
    }
}

bool ContourGraph::ReprojectPointOutsidePolygons(Point3D& point, float free_radius) {
    Polygon::SharedPtr inside_polygon = nullptr;
    bool is_inside_polygon = false;
    for (const auto& polygon : ContourGraph::contour_polygons) {
        if (polygon->is_pillar) {
            continue;
        }
        if (Geometry::PointInsidePolygon(polygon->vertices, point) &&
            !Geometry::PointInsidePolygon(
                polygon->vertices, PlannerContext::Active().free_odometry_position)) {
            inside_polygon = polygon;
            is_inside_polygon = true;
            break;
        }
    }
    if (is_inside_polygon) {
        float near_distance = PlannerContext::Active().kInfinity;
        Point3D reproject_point = point;
        Point3D free_direction(0, 0, -1);
        const int vertex_count = static_cast<int>(inside_polygon->vertices.size());
        for (int index = 0; index < vertex_count; index++) {
            const Point3D vertex = inside_polygon->vertices[index];
            const float temporary_distance_squared =
                (vertex - point).SquaredPlanarNorm();
            if (temporary_distance_squared < near_distance) {
                const Point3D first_direction =
                    (inside_polygon->vertices[Geometry::WrapIndex(index - 1,
                                                                  vertex_count)] -
                     vertex)
                        .NormalizePlanar();
                const Point3D second_direction =
                    (inside_polygon->vertices[Geometry::WrapIndex(index + 1,
                                                                  vertex_count)] -
                     vertex)
                        .NormalizePlanar();
                const Point3D direction =
                    (first_direction + second_direction).NormalizePlanar();
                if (Geometry::PointInsidePolygon(
                        inside_polygon->vertices,
                        vertex + direction * PlannerContext::Active().leaf_size)) {
                    reproject_point = vertex;
                    near_distance = temporary_distance_squared;
                    free_direction = direction;
                }
            }
        }
        const float origin_z = point.z();
        point = reproject_point - free_direction * free_radius;
        point.set_z(origin_z);
    }
    return is_inside_polygon;
}

void ContourGraph::AddContourToSets(const NavigationNode::SharedPtr& first_node,
                                    const NavigationNode::SharedPtr& second_node) {
    std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr> edge(first_node,
                                                                         second_node);
    if (first_node->id > second_node->id) {
        edge = std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>(
            second_node, first_node);
    }
    ContourGraph::global_contour_set_.insert(edge);
    if (first_node->is_boundary && second_node->is_boundary) {
        ContourGraph::boundary_contour_set_.insert(edge);
    }
}

void ContourGraph::DeleteContourFromSets(
    const NavigationNode::SharedPtr& first_node,
    const NavigationNode::SharedPtr& second_node) {
    std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr> edge(first_node,
                                                                         second_node);
    if (first_node->id > second_node->id) {
        edge = std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>(
            second_node, first_node);
    }
    ContourGraph::global_contour_set_.erase(edge);
    if (first_node->is_boundary && second_node->is_boundary) {
        ContourGraph::boundary_contour_set_.erase(edge);
    }
}

void ContourGraph::ExtractGlobalContours() {
    ContourGraph::global_contour.clear();
    ContourGraph::inactive_contour.clear();
    ContourGraph::unmatched_contour.clear();
    ContourGraph::boundary_contour.clear();
    ContourGraph::local_boundary.clear();
    ContourGraph::global_contour.reserve(ContourGraph::global_contour_set_.size());
    ContourGraph::boundary_contour.reserve(
        ContourGraph::boundary_contour_set_.size());
    for (const auto& edge : ContourGraph::global_contour_set_) {
        ContourGraph::global_contour.push_back(
            {edge.first->position, edge.second->position});
        if (IsEdgeInLocalRange(edge.first, edge.second)) {
            if (!edge.first->is_active || !edge.second->is_active) {
                ContourGraph::inactive_contour.push_back(
                    {edge.first->position, edge.second->position});
            } else if (!edge.first->is_near_node || !edge.second->is_near_node) {
                std::pair<Point3D, Point3D> unmatched_pair =
                    std::make_pair(edge.first->position, edge.second->position);
                if (edge.first->is_contour_match) {
                    unmatched_pair.first = edge.first->contour_node->position;
                } else if (edge.second->is_contour_match) {
                    unmatched_pair.second = edge.second->contour_node->position;
                }
                ContourGraph::unmatched_contour.push_back(unmatched_pair);
            }
        }
    }
    for (const auto& edge : ContourGraph::boundary_contour_set_) {
        ContourGraph::boundary_contour.push_back(
            {edge.first->position, edge.second->position});
        if (IsEdgeInLocalRange(edge.first, edge.second)) {
            ContourGraph::local_boundary.push_back(
                {edge.first->position, edge.second->position});
            bool is_new_invalid = false;
            if (!IsValidBoundary(edge.first, edge.second, is_new_invalid) &&
                is_new_invalid) {
                edge.first->invalid_boundary.insert(edge.second->id);
                edge.second->invalid_boundary.insert(edge.first->id);
            }
        }
    }
}

bool ContourGraph::IsValidBoundary(const NavigationNode::SharedPtr& first_node,
                                   const NavigationNode::SharedPtr& second_node,
                                   bool& is_new_invalid) {
    is_new_invalid = true;
    if (first_node->invalid_boundary.find(second_node->id) !=
        first_node->invalid_boundary.end()) {
        is_new_invalid = false;
        return false;
    }
    const auto connect_edge =
        ToLineSegment(ConnectPair(first_node->position, second_node->position));
    for (const auto& polygon : ContourGraph::contour_polygons) {
        if (polygon->is_pillar) {
            continue;
        }
        if (IsEdgeCollidePolygon(polygon->vertices, connect_edge)) {
            return false;
        }
    }
    return true;
}

void ContourGraph::UpdateOdometryFreePosition(
    const NavigationNode::SharedPtr& odometry_node, Point3D& global_free_position) {
    Point3D free_position = odometry_node->position;
    bool is_free_position = true;
    std::vector<Point3D> free_sample_points;
    for (const auto& polygon : ContourGraph::contour_polygons) {
        if (!polygon->is_pillar && polygon->is_robot_inside) {
            is_free_position = false;
            Geometry::CreatePointsAroundCenter(
                free_position, PlannerContext::Active().navigation_clearance_distance,
                PlannerContext::Active().leaf_size, free_sample_points);
            break;
        }
    }
    if (is_free_position) {
        is_robot_inside_polygon_ = false;
    }
    global_free_position = free_position;
    if (!is_free_position && !is_robot_inside_polygon_) {
        bool is_free_position_found = false;
        for (const auto& sample : free_sample_points) {
            bool is_sample_free = true;
            for (const auto& polygon : ContourGraph::contour_polygons) {
                if (!polygon->is_pillar &&
                    Geometry::PointInsidePolygon(polygon->vertices, sample)) {
                    is_sample_free = false;
                    break;
                }
            }
            if (is_sample_free) {
                global_free_position = sample;
                is_free_position_found = true;
                break;
            }
        }
        if (!is_free_position_found) {
            is_robot_inside_polygon_ = true;
        }
    }
}

ContourGraph::ConnectPair ContourGraph::ReprojectEdge(const ContourNode::SharedPtr& contour_node,
                                        const NavigationNode::SharedPtr& node,
                                        float distance) {
    ConnectPair edge;
    const float node_distance =
        (contour_node->position - node->position).PlanarNorm();
    constexpr float kProjectionScale = 0.4f;
    const float reference_distance =
        std::min(node_distance * kProjectionScale, distance);
    edge.start_point = ProjectNode(contour_node, reference_distance);
    edge.end_point = ProjectNode(node, reference_distance);
    return edge;
}

ContourGraph::ConnectPair ContourGraph::ReprojectEdge(const NavigationNode::SharedPtr& first_node,
                                        const NavigationNode::SharedPtr& second_node,
                                        float distance, bool is_global_check) {
    ConnectPair edge;
    const float node_distance =
        (first_node->position - second_node->position).PlanarNorm();
    constexpr float kProjectionScale = 0.4f;
    const float reference_distance =
        std::min(node_distance * kProjectionScale, distance);
    if (!is_global_check && first_node->is_contour_match &&
        first_node->contour_node->free_direction == first_node->free_direction) {
        edge.start_point =
            ProjectNode(first_node->contour_node, reference_distance);
    } else {
        edge.start_point = ProjectNode(first_node, reference_distance);
    }
    if (!is_global_check && second_node->is_contour_match &&
        second_node->contour_node->free_direction == second_node->free_direction) {
        edge.end_point =
            ProjectNode(second_node->contour_node, reference_distance);
    } else {
        edge.end_point = ProjectNode(second_node, reference_distance);
    }
    return edge;
}

void ContourGraph::ResetCurrentContour() {
    ClearContourGraph();
    ContourGraph::global_contour_set_.clear();
    ContourGraph::boundary_contour_set_.clear();
    odometry_node_ = nullptr;
    is_robot_inside_polygon_ = false;
}

void ContourGraph::AddContourNodeToGraph(
    const ContourNode::SharedPtr& contour_node) {
    if (contour_node == nullptr &&
        contour_node->free_direction == NodeFreeDirection::UNKNOWN) {
        if (PlannerContext::Active().is_debug) {
            AERROR << "CG: Add contour_node to contour graph fails, contour_node is "
                      "invaild.";
        }
        return;
    }
    ContourGraph::contour_graph.push_back(contour_node);
}

void ContourGraph::AddPolygonToContourPolygons(const Polygon::SharedPtr& polygon) {
    if (polygon == nullptr || polygon->vertices.empty()) {
        if (PlannerContext::Active().is_debug) {
            AERROR << "CG: Add polygon fails, polygon is invaild.";
        }
        return;
    }
    ContourGraph::contour_polygons.push_back(polygon);
}

bool ContourGraph::IsEdgeOverlapInHeight(const HeightPair& current_pair,
                                         HeightPair reference_pair, bool is_extend) {
    if (is_extend) {
        reference_pair.min_height -= PlannerContext::Active().height_tolerance;
        reference_pair.max_height += PlannerContext::Active().height_tolerance;
    }
    if (current_pair.max_height < reference_pair.min_height ||
        current_pair.min_height > reference_pair.max_height) {
        return false;
    }
    return true;
}

bool ContourGraph::IsEdgeInLocalRange(const NavigationNode::SharedPtr& first_node,
                                      const NavigationNode::SharedPtr& second_node) {
    return first_node->is_near_node || second_node->is_near_node ||
           NodeQuery::IsNodeInLocalRange(first_node) ||
           NodeQuery::IsNodeInLocalRange(second_node);
}

void ContourGraph::RemoveMatchWithNavigationNode(
    const NavigationNode::SharedPtr& node) {
    if (!node->is_contour_match) {
        return;
    }
    node->contour_node->is_global_match = false;
    node->contour_node->navigation_node_id = 0;
    node->contour_node = nullptr;
    node->is_contour_match = false;
}

void ContourGraph::MatchContourNodeWithNavigationNode(
    const ContourNode::SharedPtr& contour_node,
    const NavigationNode::SharedPtr& node) {
    if (contour_node == nullptr || node == nullptr) {
        return;
    }
    contour_node->is_global_match = true;
    contour_node->navigation_node_id = node->id;
    node->contour_node = contour_node;
    node->is_contour_match = true;
}

bool ContourGraph::NeedsGlobalCheck(const Point3D& first, const Point3D& second) {
    return !NodeQuery::IsPointInLocalRange(first) ||
           !NodeQuery::IsPointInLocalRange(second);
}

void ContourGraph::ClearContourGraph() {
    ContourGraph::polygon_contour_nodes.clear();
    ContourGraph::contour_graph.clear();
    ContourGraph::contour_polygons.clear();
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
