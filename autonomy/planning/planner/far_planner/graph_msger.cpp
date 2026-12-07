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
 * @file graph_msger.cpp
 * @brief FARGRAPH text serialization and position-matched graph merge.
 */
#include "autonomy/planning/planner/far_planner/graph_msger.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief One decoded vertex line.
 */
struct RemoteNode {
    NodeId id = 0;
    Pose2d pose;
    int direct = 0;
    bool frontier = false;
    bool boundary = false;
    bool navpoint = false;
    bool active = false;
    bool covered = false;
    bool finalized = false;
    unsigned observation_count = 0;
    std::uint64_t contour_id = 0;
};

/**
 * @brief One decoded chord line.
 */
struct RemoteEdge {
    NodeId a = 0;
    NodeId b = 0;
    double length = 0.0;
    double clearance = 0.0;
    bool valid = false;
    unsigned confirmations = 0;
    unsigned rejections = 0;
    bool contour_edge = false;
    bool trajectory_edge = false;
    double vertical_clearance = 0.0;
    bool terrain_checked = false;
};

/**
 * @brief Read the fixed header and both section counts.
 */
void ReadHeader(std::istream* input, int* version, std::size_t* node_count,
                std::size_t* edge_count) {
    std::string tag;
    if (!(*input >> tag >> *version) ||
        (tag != "FARGRAPH" && tag != "VISTAGRAPH") ||
        (*version != 1 && *version != 2 && *version != 3)) {
        throw std::invalid_argument("unsupported graph payload");
    }
    std::string section;
    if (!(*input >> section >> *node_count) || section != "NODES") {
        throw std::invalid_argument("graph payload has no node section");
    }
    *edge_count = 0;
}

/**
 * @brief Allocate the next free identity above every retained vertex.
 */
NodeId NextNodeId(const VisibilityGraph& graph) {
    NodeId next = 1;
    if (!graph.nodes.empty()) {
        const NodeId last = graph.nodes.rbegin()->first;
        if (last >= std::numeric_limits<NodeId>::max() - 1) {
            throw std::length_error("graph exchange node identities exhausted");
        }
        next = last + 1;
    }
    return next;
}

}  // namespace

std::string GraphMsger::Export(const VisibilityGraph& graph) {
    std::ostringstream output;
    output << std::setprecision(6) << "FARGRAPH 3\n";
    output << "NODES " << graph.nodes.size() << '\n';
    for (const auto& entry : graph.nodes) {
        const auto& node = entry.second;
        output << "N " << node.id << ' ' << node.pose.x << ' ' << node.pose.y << ' '
               << static_cast<int>(node.direct) << ' ' << (node.frontier ? 1 : 0) << ' '
               << (node.boundary ? 1 : 0) << ' ' << node.contour_id << ' '
               << (node.navpoint ? 1 : 0) << ' ' << (node.active ? 1 : 0) << ' '
               << (node.covered ? 1 : 0) << ' ' << (node.finalized ? 1 : 0) << ' '
               << node.observation_count << '\n';
    }
    output << "EDGES " << graph.edges.size() << '\n';
    for (const auto& entry : graph.edges) {
        const auto& edge = entry.second;
        const double clearance =
            std::isfinite(edge.clearance) ? edge.clearance : -1.0;
        output << "E " << edge.id.first << ' ' << edge.id.second << ' '
               << edge.length << ' ' << clearance << ' '
               << (edge.valid ? 1 : 0) << ' ' << edge.confirmations << ' '
               << edge.rejections << ' ' << (edge.contour_edge ? 1 : 0) << ' '
               << (edge.trajectory_edge ? 1 : 0) << ' '
               << (std::isfinite(edge.vertical_clearance) ? edge.vertical_clearance : -1.0)
               << ' ' << (edge.terrain_checked ? 1 : 0) << '\n';
    }
    return output.str();
}

GraphImportStats GraphMsger::Import(const std::string& text, double match_distance,
                                    VisibilityGraph* graph) {
    if (!graph || !std::isfinite(match_distance) || match_distance < 0.0) {
        throw std::invalid_argument("invalid graph import target");
    }
    std::istringstream input(text);
    int version = 0;
    std::size_t node_count = 0;
    std::size_t edge_count = 0;
    ReadHeader(&input, &version, &node_count, &edge_count);
    std::vector<RemoteNode> nodes;
    nodes.reserve(node_count);
    for (std::size_t i = 0; i < node_count; ++i) {
        std::string tag;
        RemoteNode node;
        int frontier = 0;
        int boundary = 0;
        int navpoint = 0;
        int active = 0;
        int covered = 0;
        int finalized = 0;
        if (!(input >> tag >> node.id >> node.pose.x >> node.pose.y >> node.direct >>
              frontier >> boundary >> node.contour_id) || tag != "N") {
            throw std::invalid_argument("malformed graph node");
        }
        if (version >= 2 && !(input >> navpoint)) {
            throw std::invalid_argument("malformed graph node navpoint flag");
        }
        if (version >= 3 &&
            !(input >> active >> covered >> finalized >> node.observation_count)) {
            throw std::invalid_argument("malformed graph node state flags");
        }
        node.frontier = frontier != 0;
        node.boundary = boundary != 0;
        node.navpoint = navpoint != 0;
        node.active = version >= 3 ? active != 0 : node.navpoint;
        node.covered = version >= 3 ? covered != 0 : node.navpoint;
        node.finalized = version >= 3 ? finalized != 0 : node.navpoint;
        nodes.push_back(node);
    }
    std::string section;
    if (!(input >> section >> edge_count) || section != "EDGES") {
        throw std::invalid_argument("graph payload has no edge section");
    }
    std::map<NodeId, NodeId> mapping;
    GraphImportStats stats;
    for (const auto& remote : nodes) {
        NodeId match = 0;
        double best = match_distance;
        for (const auto& entry : graph->nodes) {
            if (entry.second.navpoint != remote.navpoint) continue;
            const double distance =
                autonomy::navigation::Distance(entry.second.pose, remote.pose);
            if (distance <= best) {
                best = distance;
                match = entry.first;
            }
        }
        if (match) {
            mapping[remote.id] = match;
            VisibilityNode& local = graph->nodes[match];
            // Coverage/activity/finalization are evidence flags: importing a
            // graph must not erase evidence already observed locally.
            local.active = local.active || remote.active;
            local.covered = local.covered || remote.covered;
            local.finalized = local.finalized || remote.finalized;
            local.observation_count =
                std::max(local.observation_count, remote.observation_count);
            ++stats.nodes_merged;
            continue;
        }
        const NodeId id = NextNodeId(*graph);
        VisibilityNode node;
        node.id = id;
        node.pose = remote.pose;
        node.direct = static_cast<ContourDirect>(remote.direct);
        node.contour_id = remote.contour_id;
        node.frontier = remote.frontier;
        node.boundary = remote.boundary;
        node.navpoint = remote.navpoint;
        node.active = remote.active;
        node.covered = remote.covered;
        node.finalized = remote.finalized;
        node.observation_count = remote.observation_count;
        graph->nodes[id] = node;
        mapping[remote.id] = id;
        ++stats.nodes_added;
    }
    for (std::size_t i = 0; i < edge_count; ++i) {
        std::string tag;
        RemoteEdge edge;
        int valid = 0;
        int contour_edge = 0;
        int trajectory_edge = 0;
        int terrain_checked = 0;
        if (!(input >> tag >> edge.a >> edge.b >> edge.length >> edge.clearance >>
              valid >> edge.confirmations >> edge.rejections >> contour_edge >>
              trajectory_edge >> edge.vertical_clearance >> terrain_checked) ||
            tag != "E") {
            throw std::invalid_argument("malformed graph edge");
        }
        edge.valid = valid != 0;
        edge.contour_edge = contour_edge != 0;
        edge.trajectory_edge = trajectory_edge != 0;
        edge.terrain_checked = terrain_checked != 0;
        const auto first = mapping.find(edge.a);
        const auto second = mapping.find(edge.b);
        if (first == mapping.end() || second == mapping.end() || first->second == second->second) {
            ++stats.edges_skipped;
            continue;
        }
        const EdgeId key = EdgeKey(first->second, second->second);
        if (graph->edges.count(key)) {
            VisibilityEdge& local = graph->edges.at(key);
            const double remote_clearance = edge.clearance < 0.0
                                                ? std::numeric_limits<double>::infinity()
                                                : edge.clearance;
            const double remote_vertical = edge.vertical_clearance < 0.0
                                               ? std::numeric_limits<double>::infinity()
                                               : edge.vertical_clearance;
            local.valid = local.valid || edge.valid;
            local.confirmations = std::max(local.confirmations, edge.confirmations);
            local.rejections = std::min(local.rejections, edge.rejections);
            local.clearance = std::min(local.clearance, remote_clearance);
            local.vertical_clearance =
                std::min(local.vertical_clearance, remote_vertical);
            local.contour_edge = local.contour_edge || edge.contour_edge;
            local.trajectory_edge = local.trajectory_edge || edge.trajectory_edge;
            local.terrain_checked = local.terrain_checked || edge.terrain_checked;
            ++stats.edges_merged;
            continue;
        }
        VisibilityEdge local;
        local.id = key;
        local.length = autonomy::navigation::Distance(
            graph->nodes.at(key.first).pose, graph->nodes.at(key.second).pose);
        local.clearance = edge.clearance < 0.0
                              ? std::numeric_limits<double>::infinity()
                              : edge.clearance;
        local.valid = edge.valid;
        local.confirmations = edge.confirmations;
        local.rejections = edge.rejections;
        local.contour_edge = edge.contour_edge;
        local.trajectory_edge = edge.trajectory_edge;
        local.vertical_clearance = edge.vertical_clearance < 0.0
                                       ? std::numeric_limits<double>::infinity()
                                       : edge.vertical_clearance;
        local.terrain_checked = edge.terrain_checked;
        graph->edges[key] = local;
        ++stats.edges_added;
    }
    return stats;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
