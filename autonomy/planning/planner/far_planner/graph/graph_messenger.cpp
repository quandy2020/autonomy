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
 * @file graph_messenger.cpp
 * @brief Encode, decode, and match FAR visibility graphs (implementation).
 */

#include "autonomy/planning/planner/far_planner/graph/graph_messenger.hpp"

#include <unordered_map>

#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_operations.hpp"
#include "autonomy/planning/planner/far_planner/graph/dynamic_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Convert a geometry Point into a native Point3D.
 * @param[in] point Source geometry_msgs Point.
 * @return Point3D with the same x, y, and z.
 */
Point3D ToPoint3D(const automsgs::msgs::geometry_msgs::Point& point) {
    return Point3D(static_cast<float>(point.x()),
                   static_cast<float>(point.y()),
                   static_cast<float>(point.z()));
}

/**
 * @brief True if a live vertex should appear in the encoded graph.
 *
 * Odometry, unfinished, and outside-goal vertices are omitted.
 *
 * @param[in] node Live navigation vertex.
 * @return true when the vertex may be encoded.
 */
bool IsEncodeType(const NavigationNode::SharedPtr& node) {
    return node && !node->is_odometry && node->is_finalized && !node->IsOutsideGoal();
}

/**
 * @brief True if a nearest live vertex cannot reuse a decoded free vertex.
 *
 * Internavigation and boundary flags must match. A type mismatch forces
 * ImportGraph() to create a new vertex.
 *
 * @param[in] nearest_node Nearest live vertex, or null.
 * @param[in] node_message Decoded visibility-graph node.
 * @return true when the nearest vertex has a different free-vertex type.
 */
bool IsMismatchedFreeNode(
    const NavigationNode::SharedPtr& nearest_node,
    const automsgs::msgs::geometry_msgs::Node& node_message) {
    return nearest_node &&
           (nearest_node->is_navigation_point != node_message.is_navpoint() ||
            nearest_node->is_boundary != node_message.is_boundary());
}

/**
 * @brief True if a decoded edge may be restored onto the live graph.
 *
 * At least one endpoint must still be inactive, or both endpoints must be
 * boundary vertices. Active interior pairs keep the edges already voted by
 * DynamicGraph.
 *
 * @param[in] left_node First decoded vertex.
 * @param[in] right_node Second decoded vertex.
 * @return true when the edge should be restored.
 */
bool CanRestoreEdge(const NavigationNode::SharedPtr& left_node,
                    const NavigationNode::SharedPtr& right_node) {
    return left_node && right_node &&
           (!left_node->is_active || !right_node->is_active ||
            (left_node->is_boundary && right_node->is_boundary));
}

/**
 * @brief Resolve a decoded vertex id to the live vertex created or matched
 *        during ImportGraph().
 *
 * @param[in] node_id Id stored in the decoded graph.
 * @param[in] id_to_index Map from decoded id to decoded_nodes index.
 * @param[in] nodes Decoded vertices in message order.
 * @return Matching decoded vertex, or null if the id is unknown.
 */
NavigationNode::SharedPtr NodeFromDecodedId(
    std::size_t node_id,
    const std::unordered_map<std::size_t, std::size_t>& id_to_index,
    const std::vector<NavigationNode::SharedPtr>& nodes) {
    const auto it = id_to_index.find(node_id);
    if (it == id_to_index.end() || it->second >= nodes.size()) {
        return nullptr;
    }
    return nodes[it->second];
}

/**
 * @brief Restore every decoded neighbor id that CanRestoreEdge() accepts.
 *
 * @tparam Ids Repeated id field, such as connect_nodes or poly_connects.
 * @tparam Restore Callable invoked as restore(left, right) for each accepted pair.
 * @param[in] ids Neighbor ids stored on the decoded vertex.
 * @param[in] decoded_node Vertex that owns @p ids.
 * @param[in] id_to_index Map from decoded id to decoded_nodes index.
 * @param[in] decoded_nodes Decoded vertices in message order.
 * @param[in] restore Edge-restore callback, such as DynamicGraph::AddEdge.
 */
template <typename Ids, typename Restore>
void RestoreDecodedEdges(
    const Ids& ids,
    const NavigationNode::SharedPtr& decoded_node,
    const std::unordered_map<std::size_t, std::size_t>& id_to_index,
    const std::vector<NavigationNode::SharedPtr>& decoded_nodes,
    Restore restore) {
    for (const auto connected_id : ids) {
        const NavigationNode::SharedPtr connected_node =
            NodeFromDecodedId(connected_id, id_to_index, decoded_nodes);
        if (CanRestoreEdge(decoded_node, connected_node)) {
            restore(decoded_node, connected_node);
        }
    }
}

/**
 * @brief Append neighbor ids that themselves qualify for encoding.
 *
 * @tparam Append Callable invoked as append(id) for each encoded neighbor.
 * @param[in] neighbors Live neighbor list, such as connected_nodes.
 * @param[in] append Callback that writes one neighbor id into the message.
 */
template <typename Append>
void AppendEncodedNeighbors(const std::vector<NavigationNode::SharedPtr>& neighbors,
                            Append append) {
    for (const auto& neighbor : neighbors) {
        if (IsEncodeType(neighbor)) {
            append(static_cast<std::uint32_t>(neighbor->id));
        }
    }
}

}  // namespace

void GraphMessenger::Initialize(const ParameterHandler& params) {
    messenger_params_ = params;
    has_search_graph_ = false;
    nearest_indices_.assign(1, 0);
    nearest_distances_.assign(1, 0.f);
    graph_nodes_cloud_ = pcl::PointCloud<pcl::PointXYZI>::Ptr(
        new pcl::PointCloud<pcl::PointXYZI>());
    graph_kd_tree_ = pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr(
        new pcl::KdTreeFLANN<pcl::PointXYZI>());
    graph_kd_tree_->setSortedResults(false);
}

void GraphMessenger::EncodeGraph(
    const std::vector<NavigationNode::SharedPtr>& input_graph,
    automsgs::msgs::geometry_msgs::Graph& output_graph) {
    output_graph.clear_nodes();
    output_graph.mutable_nodes()->Reserve(static_cast<int>(input_graph.size()));
    const std::string& frame_id = output_graph.header().frame_id();
    for (const auto& node : input_graph) {
        if (!node || node->connected_nodes.empty() || !IsEncodeType(node)) {
            continue;
        }
        auto* message_node = output_graph.add_nodes();
        message_node->mutable_header()->set_frame_id(frame_id);
        *message_node->mutable_position() = CloudConvert::ToGeometryPoint(node->position);
        message_node->set_id(static_cast<std::uint32_t>(node->id));
        message_node->set_freetype(static_cast<std::uint32_t>(node->free_direction));
        message_node->set_is_covered(node->is_covered);
        message_node->set_is_frontier(node->is_frontier);
        message_node->set_is_navpoint(node->is_navigation_point);
        message_node->set_is_boundary(node->is_boundary);
        *message_node->add_surface_dirs() =
            CloudConvert::ToGeometryPoint(node->surface_directions.first);
        *message_node->add_surface_dirs() =
            CloudConvert::ToGeometryPoint(node->surface_directions.second);
        AppendEncodedNeighbors(node->connected_nodes, [&](std::uint32_t id) {
            message_node->add_connect_nodes(id);
        });
        AppendEncodedNeighbors(node->polygon_connections, [&](std::uint32_t id) {
            message_node->add_poly_connects(id);
        });
        AppendEncodedNeighbors(node->contour_connections, [&](std::uint32_t id) {
            message_node->add_contour_connects(id);
        });
        AppendEncodedNeighbors(node->trajectory_connections, [&](std::uint32_t id) {
            message_node->add_trajectory_connects(id);
        });
    }
    output_graph.set_size(static_cast<std::uint32_t>(output_graph.nodes_size()));
}

void GraphMessenger::UpdateGlobalGraph(const std::vector<NavigationNode::SharedPtr>& graph) {
    has_search_graph_ = false;
    if (graph.empty()) {
        CloudOperations::ClearKdTree(graph_nodes_cloud_, graph_kd_tree_);
    } else {
        graph_nodes_cloud_->clear();
        graph_nodes_cloud_->points.reserve(graph.size());
        for (const auto& node : graph) {
            if (!node || node->is_odometry || node->IsOutsideGoal()) {
                continue;
            }
            pcl::PointXYZI pcl_point = CloudOperations::ToPclPoint(node->position);
            pcl_point.intensity = static_cast<float>(node->id);
            graph_nodes_cloud_->points.push_back(pcl_point);
        }
        graph_nodes_cloud_->width =
            static_cast<std::uint32_t>(graph_nodes_cloud_->points.size());
        graph_nodes_cloud_->height = 1;
        if (!graph_nodes_cloud_->empty()) {
            graph_kd_tree_->setInputCloud(graph_nodes_cloud_);
            has_search_graph_ = true;
        }
    }

    last_graph_.Clear();
    last_graph_.mutable_header()->set_frame_id(messenger_params_.FrameId());
    last_graph_.set_robot_id(static_cast<std::uint32_t>(messenger_params_.RobotId()));
    EncodeGraph(graph, last_graph_);
}

void GraphMessenger::ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph) {
    if (graph.nodes_size() == 0) {
        return;
    }

    std::vector<NavigationNode::SharedPtr> decoded_nodes;
    decoded_nodes.reserve(static_cast<std::size_t>(graph.nodes_size()));
    std::unordered_map<std::size_t, std::size_t> node_id_to_index;
    node_id_to_index.reserve(static_cast<std::size_t>(graph.nodes_size()));
    for (int i = 0; i < graph.nodes_size(); ++i) {
        const auto& node = graph.nodes(i);
        NavigationNode::SharedPtr nearest_node =
            NearestNodeOnGraph(ToPoint3D(node.position()), messenger_params_.DistanceMargin());
        if (nearest_node == nullptr || IsMismatchedFreeNode(nearest_node, node)) {
            CreateDecodedNavigationNode(node, nearest_node);
            DynamicGraph::AddNodeToGraph(nearest_node);
        }
        decoded_nodes.push_back(nearest_node);
        node_id_to_index.emplace(node.id(), static_cast<std::size_t>(i));
    }

    const int votes_size = messenger_params_.VotesSize();
    for (int i = 0; i < graph.nodes_size(); ++i) {
        const auto& node = graph.nodes(i);
        const NavigationNode::SharedPtr decoded_node =
            decoded_nodes[static_cast<std::size_t>(i)];
        RestoreDecodedEdges(node.connect_nodes(), decoded_node, node_id_to_index,
                            decoded_nodes, DynamicGraph::AddEdge);
        RestoreDecodedEdges(
            node.poly_connects(), decoded_node, node_id_to_index, decoded_nodes,
            [votes_size](const NavigationNode::SharedPtr& left,
                         const NavigationNode::SharedPtr& right) {
                DynamicGraph::FillPolygonEdgeConnection(left, right, votes_size);
            });
        RestoreDecodedEdges(
            node.contour_connects(), decoded_node, node_id_to_index, decoded_nodes,
            [votes_size](const NavigationNode::SharedPtr& left,
                         const NavigationNode::SharedPtr& right) {
                DynamicGraph::FillContourConnection(left, right, votes_size);
            });
        RestoreDecodedEdges(node.trajectory_connects(), decoded_node, node_id_to_index,
                            decoded_nodes, DynamicGraph::FillTrajectoryConnection);
    }
}

NavigationNode::SharedPtr GraphMessenger::NearestNodeOnGraph(const Point3D& position,
                                                         float radius) {
    if (!has_search_graph_ || !graph_kd_tree_ || !graph_nodes_cloud_ ||
        !graph_kd_tree_->getInputCloud() || graph_kd_tree_->getInputCloud()->empty()) {
        return nullptr;
    }
    const pcl::PointXYZI pcl_point = CloudOperations::ToPclPoint(position);
    if (graph_kd_tree_->nearestKSearch(pcl_point, 1, nearest_indices_,
                                       nearest_distances_) <= 0) {
        return nullptr;
    }
    // Original FAR compares the kd-tree distance against radius as stored.
    if (nearest_distances_[0] >= radius) {
        return nullptr;
    }
    const std::size_t node_id = static_cast<std::size_t>(
        graph_nodes_cloud_->points[nearest_indices_[0]].intensity);
    return DynamicGraph::NavigationNodeFromId(node_id);
}

void GraphMessenger::CreateDecodedNavigationNode(
    const automsgs::msgs::geometry_msgs::Node& node_message,
    NavigationNode::SharedPtr& node) {
    const Point3D position = ToPoint3D(node_message.position());
    DynamicGraph::CreateNavigationNodeFromPoint(
        position, node, false, node_message.is_navpoint(), false,
        node_message.is_boundary());
    node->is_active = false;
    node->is_covered = node_message.is_covered();
    node->is_frontier = node_message.is_frontier();
    DynamicGraph::FillFrontierVotes(node, node_message.is_frontier());
    node->is_finalized = true;
    node->position_history.assign(messenger_params_.PoolSize(), position);

    Point3D first(1, 0, 0);
    Point3D second(-1, 0, 0);
    if (node_message.surface_dirs_size() >= 2) {
        first = ToPoint3D(node_message.surface_dirs(0));
        second = ToPoint3D(node_message.surface_dirs(1));
    }
    const std::pair<Point3D, Point3D> surface_pair = {first, second};
    node->free_direction = static_cast<NodeFreeDirection>(node_message.freetype());
    node->surface_directions = surface_pair;
    node->surface_direction_history.assign(messenger_params_.PoolSize(), surface_pair);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
