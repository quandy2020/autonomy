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
 * @file graph_messenger.hpp
 * @brief Encode, decode, and match FAR visibility graphs.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_GRAPH_MESSENGER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_GRAPH_MESSENGER_HPP_

#include <vector>

#include <automsgs/msgs/geometry_msgs/visibility_graph.pb.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "autonomy/common/macros.hpp"
#include "autonomy/planning/planner/far_planner/common/navigation_node.hpp"
#include "autonomy/planning/planner/far_planner/graph/parameter_handler.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::GraphMessenger
 * @brief Encodes the live graph and imports decoded graphs from other robots.
 *
 * UpdateGlobalGraph() rebuilds a kd-tree over live vertices and writes a
 * visibility-graph snapshot. ImportGraph() matches decoded vertices against
 * that tree, creates missing vertices, and restores polygon, contour, and
 * trajectory edges.
 */
class GraphMessenger {
public:
    /**
     * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
     */
    AUTONOMY_SMART_PTR_DEFINITIONS(GraphMessenger)

    /**
     * @brief Construct an idle messenger.
     *
     * Call Initialize() before encode or import. The kd-tree is empty until
     * then.
     */
    GraphMessenger() = default;

    /**
     * @brief Destroy the messenger.
     */
    ~GraphMessenger() = default;

    /**
     * @brief Store parameters and allocate the graph kd-tree.
     *
     * Copies frame id, robot id, vote length, and match radius. Allocates the
     * vertex cloud and kd-tree, and sizes the reused nearest-neighbor buffers.
     *
     * @param[in] params Frame, robot id, and match thresholds.
     */
    void Initialize(const ParameterHandler& params);

    /**
     * @brief Rebuild the kd-tree from the live graph and encode a snapshot.
     *
     * Odometry and outside-goal vertices are omitted from the search cloud.
     * The encoded snapshot is stored for LastEncodedGraph().
     *
     * @param[in] graph Current navigation vertices.
     */
    void UpdateGlobalGraph(const std::vector<NavigationNode::SharedPtr>& graph);

    /**
     * @brief Merge a decoded graph into the live DynamicGraph.
     *
     * Each decoded vertex is matched to the nearest live vertex inside the
     * match radius. A missing or type-mismatched vertex is created as an
     * inactive finalized vertex. Edges are restored only when at least one
     * endpoint is inactive, or both endpoints are boundary vertices.
     *
     * @param[in] graph Incoming visibility graph. An empty graph is ignored.
     */
    void ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph);

    /**
     * @brief Last graph encoded by UpdateGlobalGraph().
     *
     * @return Encoded visibility graph. The reference stays valid until the
     *         next UpdateGlobalGraph() call.
     */
    const automsgs::msgs::geometry_msgs::Graph& LastEncodedGraph() const {
        return last_graph_;
    }

private:
    /**
     * @brief Create a finalized vertex from a decoded graph node.
     *
     * Copies position, free-space label, coverage, frontier, navigation-point,
     * and boundary flags. The new vertex starts inactive. Position and
     * direction histories are filled to PoolSize() so the filters stay settled.
     *
     * @param[in] node_message Decoded visibility-graph node.
     * @param[out] node Created navigation vertex.
     */
    void CreateDecodedNavigationNode(
        const automsgs::msgs::geometry_msgs::Node& node_message,
        NavigationNode::SharedPtr& node);

    /**
     * @brief Find the nearest live vertex within the match radius.
     *
     * Uses the kd-tree rebuilt by UpdateGlobalGraph(). The stored kd-tree
     * distance is compared against @p radius the same way as the original FAR
     * messenger.
     *
     * @param[in] position Query position in the world frame.
     * @param[in] radius Match radius from ParameterHandler::DistanceMargin().
     * @return Matched vertex, or null when the tree is empty or the nearest
     *         vertex lies outside @p radius.
     */
    NavigationNode::SharedPtr NearestNodeOnGraph(const Point3D& position, float radius);

    /**
     * @brief Write finalized vertices and their edges into a graph message.
     *
     * Only finalized, non-odometry vertices that are not outside the goal and
     * that still hold at least one visibility edge are encoded. Neighbor ids
     * are written only for vertices that themselves qualify for encoding.
     *
     * @param[in] input_graph Live navigation vertices.
     * @param[out] output_graph Encoded visibility graph. Existing nodes are
     *             cleared first. The header frame id must already be set.
     */
    void EncodeGraph(const std::vector<NavigationNode::SharedPtr>& input_graph,
                     automsgs::msgs::geometry_msgs::Graph& output_graph);

    // Encode, decode, and match thresholds.
    ParameterHandler messenger_params_;
    // True after the kd-tree holds at least one searchable vertex.
    bool has_search_graph_ = false;
    // Vertex cloud whose intensity stores the node id.
    pcl::PointCloud<pcl::PointXYZI>::Ptr graph_nodes_cloud_;
    // Kd-tree over graph_nodes_cloud_ for nearest-vertex matching.
    pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr graph_kd_tree_;
    // Reused nearest-neighbor index buffer.
    std::vector<int> nearest_indices_;
    // Reused nearest-neighbor distance buffer.
    std::vector<float> nearest_distances_;
    // Last encoded snapshot returned by LastEncodedGraph.
    automsgs::msgs::geometry_msgs::Graph last_graph_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_GRAPH_GRAPH_MESSENGER_HPP_
