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
 * @file dp_visualizer.hpp
 * @brief Original FAR marker assembly for graph, contour, and path debug views.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_VISUALIZER_DP_VISUALIZER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_VISUALIZER_DP_VISUALIZER_HPP_

#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include <automsgs/msgs/visualization_msgs/marker.pb.h>
#include <automsgs/msgs/visualization_msgs/marker_array.pb.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/planning/planner/far_planner/common/contour_node.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"
#include "autonomy/planning/planner/far_planner/common/point.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Marker colors used by the original FAR debug visualizer.
 */
enum VizColor {
    kRed = 0,      ///< Pure red.
    kOrange = 1,   ///< Orange.
    kBlack = 2,    ///< Near-black.
    kYellow = 3,   ///< Yellow.
    kBlue = 4,     ///< Blue.
    kGreen = 5,    ///< Green.
    kEmerald = 6,  ///< Cyan-green.
    kWhite = 7,    ///< Near-white.
    kMagenta = 8,  ///< Magenta; original FAR spelling was MAGNA.
    kPurple = 9    ///< Purple.
};

/**
 * @class autonomy::planning::planner::far_planner::DPVisualizer
 * @brief Assembles visualization markers for the live FAR graph and contours.
 *
 * Native code no longer creates ROS publishers. Markers are accumulated in a
 * set and copied into LastMarkers() when PublishVisualization() runs.
 * PlannerVisualizer remains the Autoviz output used by PlannerServer.
 */
class DPVisualizer {
public:
    /**
     * @class autonomy::planning::planner::far_planner::DPVisualizer::MarkerHash
     * @brief Hash a marker by type, namespace, and id.
     */
    class MarkerHash {
    public:
        /**
         * @brief Combine marker identity fields into a hash.
         * @param[in] marker Marker to hash.
         * @return Hash of type, namespace, and id.
         */
        std::size_t operator()(const automsgs::msgs::visualization_msgs::Marker& marker) const {
            std::size_t seed = 0;
            seed ^= std::hash<int>{}(static_cast<int>(marker.type())) + 0x9e3779b9 + (seed << 6) +
                    (seed >> 2);
            seed ^= std::hash<std::string>{}(marker.ns()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            seed ^= std::hash<int>{}(marker.id()) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            return seed;
        }
    };

    /**
     * @class autonomy::planning::planner::far_planner::DPVisualizer::MarkerEqual
     * @brief Equality of two markers by type, namespace, and id.
     */
    class MarkerEqual {
    public:
        /**
         * @brief Compare two markers by identity fields.
         * @param[in] left Left-hand marker.
         * @param[in] right Right-hand marker.
         * @return true when type, namespace, and id match.
         */
        bool operator()(const automsgs::msgs::visualization_msgs::Marker& left,
                        const automsgs::msgs::visualization_msgs::Marker& right) const {
            return left.ns() == right.ns() && left.id() == right.id() && left.type() == right.type();
        }
    };

    /**
     * @brief Construct an idle visualizer; call Initialize() before drawing.
     */
    DPVisualizer() = default;

    /**
     * @brief Destroy the visualizer.
     */
    ~DPVisualizer() = default;

    /**
     * @brief Allocate the debug cloud and clear accumulated markers.
     */
    void Initialize();

    /**
     * @brief Add a sphere-list marker for a set of navigation vertices.
     *
     * Null vertices are skipped.
     *
     * @param[in] nodes Vertices to draw.
     * @param[in] marker_namespace Marker namespace.
     * @param[in] color Marker color.
     * @param[in] scale Sphere diameter before the visualization ratio.
     * @param[in] alpha Marker opacity.
     */
    void VisualizeNodes(const std::vector<NavigationNode::SharedPtr>& nodes,
                        const std::string& marker_namespace, VizColor color, float scale = 0.75f,
                        float alpha = 0.75f);

    /**
     * @brief Add line-list markers for matched and unmatched global contours.
     *
     * @param[in] contour_pairs Matched contour segments.
     * @param[in] unmatched_pairs Unmatched contour segments.
     */
    void VisualizeGlobalPolygons(const std::vector<std::pair<Point3D, Point3D>>& contour_pairs,
                                 const std::vector<std::pair<Point3D, Point3D>>& unmatched_pairs);

    /**
     * @brief Add markers for a viewpoint extension from a navigation vertex.
     *
     * Draws the origin sphere, extended sphere, ray, and the two surface
     * directions of @p origin_node when it is not a pillar.
     *
     * @param[in] origin_node Vertex whose viewpoint is extended.
     * @param[in] extend_point Extended viewpoint position.
     */
    void VisualizeViewpointExtend(const NavigationNode::SharedPtr& origin_node,
                                  const Point3D& extend_point);

    /**
     * @brief Add a line-strip marker for the current global path.
     *
     * Free-nav paths are green; attemptable paths are blue.
     *
     * @param[in] global_path Path vertices from odometry to goal.
     * @param[in] is_free_nav True when the path is a free-nav path.
     */
    void VisualizePath(const std::vector<NavigationNode::SharedPtr>& global_path,
                       bool is_free_nav = false);

    /**
     * @brief Add cube-list markers for neighbor and occupancy map cells.
     *
     * @param[in] neighbor_centers Neighbor cell centers.
     * @param[in] occupancy_centers Occupied cell centers.
     * @param[in] cell_length Horizontal cell size.
     * @param[in] cell_height Vertical cell size.
     */
    void VisualizeMapGrids(const std::vector<Point3D>& neighbor_centers,
                           const std::vector<Point3D>& occupancy_centers, float cell_length,
                           float cell_height);

    /**
     * @brief Add vertex, edge, and surface-direction markers for the contour graph.
     *
     * Null contour nodes are skipped. Surface directions are omitted for pillars.
     *
     * @param[in] contour_graph Contour vertices to draw.
     */
    void VisualizeContourGraph(const std::vector<ContourNode::SharedPtr>& contour_graph);

    /**
     * @brief Add a sphere marker at a single world point.
     *
     * @param[in] point World position.
     * @param[in] marker_namespace Marker namespace.
     * @param[in] color Marker color.
     * @param[in] scale Sphere diameter before the visualization ratio.
     * @param[in] alpha Marker opacity.
     */
    void VisualizePoint(const Point3D& point, const std::string& marker_namespace, VizColor color,
                        float scale = 1.0f, float alpha = 0.9f);

    /**
     * @brief Add vertex, edge, and surface-direction markers for the visibility graph.
     *
     * Invalid boundary pairs are omitted. Polygon, contour, trajectory, odometry,
     * and goal edges use distinct namespaces. Null vertices are skipped.
     *
     * @param[in] graph Visibility-graph vertices to draw.
     */
    void VisualizeGraph(const std::vector<NavigationNode::SharedPtr>& graph);

    /**
     * @brief Convert a debug cloud into a PointCloud2 message.
     *
     * Native FAR does not publish this cloud. The conversion is retained so
     * Scheduler can keep the original visualization call sites.
     *
     * @param[in] cloud Cloud to convert; ignored when null.
     */
    void VisualizePointCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud);

    /**
     * @brief Copy accumulated markers into LastMarkers() and clear the set.
     */
    void PublishVisualization() {
        last_markers_.Clear();
        for (const auto& marker : marker_set_) {
            *last_markers_.add_markers() = marker;
        }
        marker_set_.clear();
    }

    /**
     * @brief Markers copied by the last PublishVisualization() call.
     * @return Marker array assembled for debug consumers.
     */
    const automsgs::msgs::visualization_msgs::MarkerArray& LastMarkers() const {
        return last_markers_;
    }

    /**
     * @brief Fill header, scale, pose, and color of a marker.
     *
     * Scale is multiplied by @p scale_ratio, which defaults to the active
     * visualization ratio.
     *
     * @param[in] color Marker color.
     * @param[in] marker_namespace Marker namespace.
     * @param[in] scale Unscaled marker size.
     * @param[in] alpha Marker opacity.
     * @param[out] marker Marker to fill.
     * @param[in] scale_ratio Multiplier applied to @p scale.
     */
    static void SetMarker(VizColor color, const std::string& marker_namespace, float scale,
                          float alpha, automsgs::msgs::visualization_msgs::Marker& marker,
                          float scale_ratio = PlannerContext::Active().visualization_ratio);

    /**
     * @brief Write RGB values for @p color and the given opacity.
     *
     * @param[in] color Marker color.
     * @param[in] alpha Marker opacity.
     * @param[out] marker Marker whose color field is overwritten.
     */
    static void SetColor(VizColor color, float alpha,
                         automsgs::msgs::visualization_msgs::Marker& marker);

private:
    /**
     * @brief Insert @p marker into the accumulated set, replacing the same identity.
     * @param[in] marker Marker to store.
     */
    void InsertMarker(const automsgs::msgs::visualization_msgs::Marker& marker) {
        marker_set_.insert(marker);
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr point_cloud_;
    std::unordered_set<automsgs::msgs::visualization_msgs::Marker, MarkerHash, MarkerEqual>
        marker_set_;
    automsgs::msgs::visualization_msgs::MarkerArray last_markers_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_VISUALIZER_DP_VISUALIZER_HPP_
