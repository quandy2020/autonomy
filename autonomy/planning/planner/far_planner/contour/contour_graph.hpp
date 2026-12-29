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
 * @file contour_graph.hpp
 * @brief Contour polygons, vertex matching, and free-space connection tests.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_GRAPH_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_GRAPH_HPP_

#include <algorithm>
#include <cmath>
#include <memory>
#include <unordered_set>
#include <utility>
#include <vector>

#include <opencv2/core.hpp>

#include "autonomy/common/logging.hpp"
#include "autonomy/common/macros.hpp"
#include "autonomy/common/math/line_segment2d.hpp"
#include "autonomy/planning/planner/far_planner/common/geometry.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/node_query.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/common/surface_direction.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

class StaticSnapshot;

/**
 * @class autonomy::planning::planner::far_planner::ContourGraph
 * @brief Builds contour polygons and tests visibility connections against them.
 */
class ContourGraph {
    friend class StaticSnapshot;

public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(ContourGraph)

    /**
     * @brief Construct an empty contour graph.
     */
    ContourGraph() = default;

    /**
     * @brief Destroy the contour graph.
     */
    ~ContourGraph() = default;

    /**
     * @brief Apply the pillar perimeter threshold and clear contour state.
     * @param[in] pillar_perimeter Perimeter below which a contour is a pillar.
     */
    void Initialize(float pillar_perimeter);

    /**
     * @brief Rebuild polygons and contour vertices from extracted contours.
     * @param[in] odometry_node Current odometry vertex.
     * @param[in] filtered_contours World-frame contours.
     */
    void UpdateContourGraph(const NavigationNode::SharedPtr& odometry_node,
                            const std::vector<std::vector<Point3D>>& filtered_contours);

    /**
     * @brief Match contour vertices to nearby navigation nodes.
     * @param[in] global_nodes Full navigation graph.
     * @param[in] near_nodes Local navigation nodes.
     * @param[out] new_convex_vertices Unmatched convex contour vertices.
     */
    void MatchContourWithNavigationGraph(
        const std::vector<NavigationNode::SharedPtr>& global_nodes,
        const std::vector<NavigationNode::SharedPtr>& near_nodes,
        std::vector<ContourNode::SharedPtr>& new_convex_vertices);

    /**
     * @brief Rebuild global, unmatched, inactive, and boundary contour edges.
     */
    void ExtractGlobalContours();

    /**
     * @brief Match an out-of-range node onto a nearby contour line.
     * @param[in] out_of_range_node Out-of-range navigation node.
     * @param[in] near_nodes Local navigation nodes.
     * @return Matched near node, or null.
     */
    static NavigationNode::SharedPtr MatchOutOfRangeNodeWithContourNode(
        const NavigationNode::SharedPtr& out_of_range_node,
        const std::vector<NavigationNode::SharedPtr>& near_nodes);

    /**
     * @brief True if the line from an in-range node to an out-of-range node
     *        matches a contour edge.
     * @param[in] in_range_node In-range navigation node.
     * @param[in] out_of_range_node Out-of-range navigation node.
     * @param[out] matched_contour_node Contour vertex at the far end of the match.
     * @return true when a contour line match is found.
     */
    static bool IsContourLineMatch(const NavigationNode::SharedPtr& in_range_node,
                                   const NavigationNode::SharedPtr& out_of_range_node,
                                   ContourNode::SharedPtr& matched_contour_node);

    /**
     * @brief True if two navigation nodes connect along a contour.
     * @param[in] first_node First navigation node.
     * @param[in] second_node Second navigation node.
     * @return true when the matched contour vertices connect.
     */
    static bool IsNavigationNodesConnectFromContour(
        const NavigationNode::SharedPtr& first_node,
        const NavigationNode::SharedPtr& second_node);

    /**
     * @brief True if two contour vertices connect along their polygon.
     * @param[in] first_node First contour vertex.
     * @param[in] second_node Second contour vertex.
     * @return true when the vertices connect without a blocking match.
     */
    static bool IsContourNodesConnectFromContour(
        const ContourNode::SharedPtr& first_node,
        const ContourNode::SharedPtr& second_node);

    /**
     * @brief True if two navigation nodes connect without hitting a polygon.
     * @param[in] first_node First navigation node.
     * @param[in] second_node Second navigation node.
     * @return true when the connection is free.
     */
    static bool IsNavigationNodesConnectFreePolygon(
        const NavigationNode::SharedPtr& first_node,
        const NavigationNode::SharedPtr& second_node);

    /**
     * @brief True if a navigation node can connect to the goal.
     * @param[in] node Navigation node.
     * @param[in] goal Goal node.
     * @return true when the connection is free.
     */
    static bool IsNavigationToGoalConnectFreePolygon(
        const NavigationNode::SharedPtr& node,
        const NavigationNode::SharedPtr& goal);

    /**
     * @brief True if two points connect without hitting a polygon.
     * @param[in] first First point.
     * @param[in] second Second point.
     * @return true when the connection is free.
     */
    static bool ArePointsConnectFreePolygon(const Point3D& first, const Point3D& second);

    /**
     * @brief True if the segment hits a boundary contour.
     * @param[in] first Segment start.
     * @param[in] second Segment end.
     * @return true when a boundary edge is hit.
     */
    static bool IsEdgeCollideBoundary(const Point3D& first, const Point3D& second);

    /**
     * @brief Bind a contour vertex to a navigation node.
     * @param[in] contour_node Contour vertex.
     * @param[in] node Navigation node.
     */
    static void MatchContourNodeWithNavigationNode(
        const ContourNode::SharedPtr& contour_node,
        const NavigationNode::SharedPtr& node);

    /**
     * @brief Push `point` out of a polygon that does not contain free odometry.
     * @param[in,out] point Query point.
     * @param[in] free_radius Offset applied after snapping to a convex vertex.
     * @return true when the point was inside such a polygon.
     */
    static bool ReprojectPointOutsidePolygons(Point3D& point, float free_radius);

    /**
     * @brief Insert a contour edge into the global and boundary sets.
     * @param[in] first_node First endpoint.
     * @param[in] second_node Second endpoint.
     */
    static void AddContourToSets(const NavigationNode::SharedPtr& first_node,
                                 const NavigationNode::SharedPtr& second_node);

    /**
     * @brief Remove a contour edge from the global and boundary sets.
     * @param[in] first_node First endpoint.
     * @param[in] second_node Second endpoint.
     */
    static void DeleteContourFromSets(const NavigationNode::SharedPtr& first_node,
                                      const NavigationNode::SharedPtr& second_node);

    /**
     * @brief Clear polygons, contour vertices, and contour edge sets.
     */
    void ResetCurrentContour();

    // First contour vertex of each polygon.
    static std::vector<ContourNode::SharedPtr> polygon_contour_nodes;
    // Live contour vertices.
    static std::vector<ContourNode::SharedPtr> contour_graph;
    // Contour polygons of the current frame.
    static std::vector<Polygon::SharedPtr> contour_polygons;
    // Global contour edges as point pairs.
    static std::vector<std::pair<Point3D, Point3D>> global_contour;
    // Unmatched local contour edges.
    static std::vector<std::pair<Point3D, Point3D>> unmatched_contour;
    // Inactive local contour edges.
    static std::vector<std::pair<Point3D, Point3D>> inactive_contour;
    // Boundary contour edges.
    static std::vector<std::pair<Point3D, Point3D>> boundary_contour;
    // Local subset of boundary contour edges.
    static std::vector<std::pair<Point3D, Point3D>> local_boundary;

private:
    /**
     * @brief Closed height interval spanned by a contour edge.
     */
    class HeightPair {
    public:
        HeightPair() : min_height(0.f), max_height(0.f) {}

        HeightPair(float min_height, float max_height)
            : min_height(min_height), max_height(max_height) {}

        HeightPair(const Point3D& first, const Point3D& second)
            : min_height(std::min(first.z(), second.z())),
              max_height(std::max(first.z(), second.z())) {}

        // Lower bound of the interval.
        float min_height;
        // Upper bound of the interval.
        float max_height;
    };

    /**
     * @brief Planar segment used to test contour and polygon collisions.
     */
    class ConnectPair {
    public:
        ConnectPair() = default;

        ConnectPair(const cv::Point2f& start, const cv::Point2f& end)
            : start_point(start), end_point(end) {}

        ConnectPair(const Point3D& start, const Point3D& end)
            : start_point(start.x(), start.y()), end_point(end.x(), end.y()) {}

        // Start endpoint in the planar frame.
        cv::Point2f start_point;
        // End endpoint in the planar frame.
        cv::Point2f end_point;
    };

    /**
     * @brief Append a valid contour vertex to the live graph.
     * @param[in] contour_node Vertex to add.
     */
    void AddContourNodeToGraph(const ContourNode::SharedPtr& contour_node);

    /**
     * @brief Append a valid polygon to the contour polygon list.
     * @param[in] polygon Polygon to add.
     */
    void AddPolygonToContourPolygons(const Polygon::SharedPtr& polygon);

    /**
     * @brief True if two nodes share a height within the tolerance.
     * @tparam FirstNode Pointer-like node type.
     * @tparam SecondNode Pointer-like node type.
     * @param[in] first_node First node.
     * @param[in] second_node Second node.
     * @return true when the nodes may match in height.
     */
    template <typename FirstNode, typename SecondNode>
    static bool IsWithinMatchHeight(const FirstNode& first_node,
                                const SecondNode& second_node) {
        return std::abs(first_node->position.z() - second_node->position.z()) <
               PlannerContext::Active().height_tolerance;
    }

    /**
     * @brief True if two height intervals overlap, optionally after extension.
     * @param[in] current_pair Query interval.
     * @param[in] reference_pair Reference interval.
     * @param[in] is_extend True to expand the reference by height_tolerance.
     * @return true when the intervals overlap.
     */
    static bool IsEdgeOverlapInHeight(const HeightPair& current_pair,
                                      HeightPair reference_pair,
                                      bool is_extend = true);

    /**
     * @brief True if either node is inside the local range.
     * @param[in] first_node First node.
     * @param[in] second_node Second node.
     * @return true when the edge is local.
     */
    static bool IsEdgeInLocalRange(const NavigationNode::SharedPtr& first_node,
                                   const NavigationNode::SharedPtr& second_node);

    /**
     * @brief Planar projection direction of a contour or navigation node.
     * @tparam Node Pointer-like node type.
     * @param[in] node Node whose free direction is used.
     * @return Unit-less planar direction; zero for pillars / unknown.
     */
    template <typename Node>
    static cv::Point2f NodeProjectDirection(const Node& node) {
        cv::Point2f project_direction(0, 0);
        if (node->free_direction != NodeFreeDirection::PILLAR &&
            node->free_direction != NodeFreeDirection::UNKNOWN) {
            const Point3D topology_direction =
                SurfaceDirection::SurfaceTopologyDirection(node->surface_directions);
            if (node->free_direction == NodeFreeDirection::CONCAVE) {
                project_direction =
                    cv::Point2f(topology_direction.x(), topology_direction.y());
            } else {
                project_direction =
                    cv::Point2f(-topology_direction.x(), -topology_direction.y());
            }
        }
        return project_direction;
    }

    /**
     * @brief Offset a node along its projection direction.
     * @tparam Node Pointer-like node type.
     * @param[in] node Node to project.
     * @param[in] distance Offset length.
     * @return Projected planar point.
     */
    template <typename Node>
    static cv::Point2f ProjectNode(const Node& node, float distance) {
        const cv::Point2f node_point(node->position.x(), node->position.y());
        return node_point + distance * NodeProjectDirection(node);
    }

    /**
     * @brief Clear a navigation node's contour match.
     * @param[in] node Navigation node.
     */
    static void RemoveMatchWithNavigationNode(const NavigationNode::SharedPtr& node);

    /**
     * @brief Mark unmatched contour vertices that are required to enclose polygons.
     */
    void CheckPolygonEnclosure();

    /**
     * @brief First globally matched vertex walking forward from `contour_node`.
     * @param[in] contour_node Start vertex.
     * @return Matched vertex, or null.
     */
    ContourNode::SharedPtr FirstMatchedContourNode(
        const ContourNode::SharedPtr& contour_node);

    /**
     * @brief Move free odometry out of polygons that contain the robot.
     * @param[in] odometry_node Current odometry vertex.
     * @param[out] global_free_position Free sample in the world frame.
     */
    void UpdateOdometryFreePosition(const NavigationNode::SharedPtr& odometry_node,
                                    Point3D& global_free_position);

    /**
     * @brief True if contour vertices connect in order without leaving the cylinder.
     * @param[in] first_node First contour vertex.
     * @param[in] second_node Second contour vertex.
     * @param[out] block_vertex First vertex that leaves the cylinder.
     * @return true when the ordered connection is free.
     */
    static bool IsContourNodesConnectWithinOrder(
        const ContourNode::SharedPtr& first_node,
        const ContourNode::SharedPtr& second_node,
        ContourNode::SharedPtr& block_vertex);

    /**
     * @brief True if a projected edge is free of polygon and contour collisions.
     * @param[in] connect_edge Projected connection.
     * @param[in] boundary_edge Connection used against boundary contours.
     * @param[in] height_pair Height interval of the connection.
     * @param[in] is_global_check True to test against the global contour set.
     * @return true when the connection is free.
     */
    static bool IsPointsConnectFreePolygon(const ConnectPair& connect_edge,
                                           const ConnectPair& boundary_edge,
                                           const HeightPair height_pair,
                                           bool is_global_check);

    /**
     * @brief Project a navigation-to-navigation edge along free directions.
     * @param[in] first_node First navigation node.
     * @param[in] second_node Second navigation node.
     * @param[in] distance Maximum projection length.
     * @param[in] is_global_check True to skip contour-node projection.
     * @return Projected planar edge.
     */
    static ConnectPair ReprojectEdge(const NavigationNode::SharedPtr& first_node,
                                     const NavigationNode::SharedPtr& second_node,
                                     float distance, bool is_global_check);

    /**
     * @brief Project a contour-to-navigation edge along free directions.
     * @param[in] contour_node Contour vertex.
     * @param[in] node Navigation node.
     * @param[in] distance Maximum projection length.
     * @return Projected planar edge.
     */
    static ConnectPair ReprojectEdge(const ContourNode::SharedPtr& contour_node,
                                     const NavigationNode::SharedPtr& node,
                                     float distance);

    /**
     * @brief True if `edge` intersects any edge of `polygon`.
     * @param[in] polygon Polygon vertices.
     * @param[in] edge Query edge.
     * @return true when an intersection exists.
     */
    static bool IsEdgeCollidePolygon(
        const std::vector<Point3D>& polygon,
        const autonomy::common::math::LineSegment2d& edge);

    /**
     * @brief True if `edge` intersects `line`.
     * @param[in] line Contour segment.
     * @param[in] edge Query edge.
     * @return true when the segments intersect.
     */
    static bool IsEdgeCollideSegment(
        const std::pair<Point3D, Point3D>& line,
        const autonomy::common::math::LineSegment2d& edge);

    /**
     * @brief Convert a projected connection to a planar line segment.
     * @param[in] edge Projected connection.
     * @return Segment in the xy plane.
     */
    static autonomy::common::math::LineSegment2d ToLineSegment(
        const ConnectPair& edge);

    /**
     * @brief True if the match line from a contour vertex to a node is free.
     * @param[in] matched_contour_node Contour vertex.
     * @param[in] matched_navigation_node Navigation node.
     * @param[in] is_global_check True to use the global contour set.
     * @return true when the match line is free.
     */
    static bool IsContourMatchLineFreePolygon(
        const ContourNode::SharedPtr& matched_contour_node,
        const NavigationNode::SharedPtr& matched_navigation_node,
        bool is_global_check);

    /**
     * @brief True if a boundary edge does not hit a local polygon.
     * @param[in] first_node First boundary node.
     * @param[in] second_node Second boundary node.
     * @param[out] is_new_invalid True if this invalidity was not already recorded.
     * @return true when the boundary edge is valid.
     */
    static bool IsValidBoundary(const NavigationNode::SharedPtr& first_node,
                                const NavigationNode::SharedPtr& second_node,
                                bool& is_new_invalid);

    /**
     * @brief True if either point lies outside the local range.
     * @param[in] first First point.
     * @param[in] second Second point.
     * @return true when a global contour check is required.
     */
    static bool NeedsGlobalCheck(const Point3D& first, const Point3D& second);

    /**
     * @brief Clear polygons and contour vertices of the current frame.
     */
    void ClearContourGraph();

    /**
     * @brief True if the contour perimeter is below the pillar threshold.
     * @param[in] vertex_points Polygon vertices.
     * @param[out] perimeter Computed perimeter.
     * @return true when the polygon is a pillar.
     */
    bool IsPillarPolygon(const std::vector<Point3D>& vertex_points, float& perimeter);

    /**
     * @brief Allocate a contour vertex on `polygon`.
     * @param[in] position Vertex position.
     * @param[out] contour_node Created vertex.
     * @param[in] polygon Parent polygon.
     * @param[in] is_pillar True for a pillar vertex.
     */
    void CreateContourNode(const Point3D& position,
                           ContourNode::SharedPtr& contour_node,
                           const Polygon::SharedPtr& polygon, bool is_pillar);

    /**
     * @brief Allocate a polygon from contour vertices.
     * @param[in] polygon_points Contour vertices.
     * @param[out] polygon Created polygon.
     */
    void CreatePolygon(const std::vector<Point3D>& polygon_points,
                       Polygon::SharedPtr& polygon);

    /**
     * @brief Nearest compatible navigation node for a contour vertex.
     * @param[in] contour_node Contour vertex.
     * @param[in] near_nodes Local navigation nodes.
     * @return Matched node, or null.
     */
    NavigationNode::SharedPtr NearestNavigationNodeForContourNode(
        const ContourNode::SharedPtr& contour_node,
        const std::vector<NavigationNode::SharedPtr>& near_nodes);

    /**
     * @brief Classify a contour vertex as convex, concave, or pillar.
     * @param[in] contour_node Vertex to classify.
     */
    void AnalyzeConvexityOfContourNode(const ContourNode::SharedPtr& contour_node);

    /**
     * @brief Compute surface directions and convexity for every contour vertex.
     * @param[in] contour_graph Contour vertices of the current frame.
     */
    void AnalyzeSurfaceAngleAndConvexity(
        const std::vector<ContourNode::SharedPtr>& contour_graph);

    // Perimeter below which a contour is treated as a pillar.
    float pillar_perimeter_ = 0.f;
    // Cosine of pi minus half the alignment tolerance.
    float align_angle_cosine_;
    // Current odometry vertex.
    NavigationNode::SharedPtr odometry_node_ = nullptr;
    // True if free odometry could not be moved out of a polygon.
    bool is_robot_inside_polygon_ = false;

    // Global contour edges keyed by endpoint ids.
    static std::unordered_set<std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>,
                              NavigationEdgeHash>
        global_contour_set_;
    // Boundary contour edges keyed by endpoint ids.
    static std::unordered_set<std::pair<NavigationNode::SharedPtr, NavigationNode::SharedPtr>,
                              NavigationEdgeHash>
        boundary_contour_set_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_CONTOUR_CONTOUR_GRAPH_HPP_
