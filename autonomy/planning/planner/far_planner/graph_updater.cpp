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

/** @file graph_updater.cpp
 * @brief Update contour vertices and affected visibility edges while retaining identities.
 * @details One update is an ordered pipeline: admit the snapshot, reconcile
 *          polygons and vertices, refresh affected chords, grow the new
 *          neighbourhood, then age pending votes. Each stage is a named
 *          private step so the invariants stay reviewable in isolation.
 */
#include "autonomy/planning/planner/far_planner/graph_updater.hpp"

#include <algorithm>
#include <cstdlib>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#include "autonomy/planning/planner/far_planner/contour_polygon.hpp"
#include "autonomy/planning/planner/far_planner/contour_detector.hpp"
#include "autonomy/planning/planner/far_planner/edge_admission.hpp"
#include "autonomy/planning/planner/far_planner/polygon_geometry.hpp"
#include "autonomy/planning/planner/far_planner/boundary_handler.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

/**
 * @brief Micrometer lattice key that survives rolling window shifts.
 */
using PositionKey = std::pair<long double, long double>;

/**
 * @brief Match contour coordinates across rolling grid windows.
 */
PositionKey Key(const Pose2d& pose) {
    const long double x = std::round(static_cast<long double>(pose.x) * 1e6L);
    const long double y = std::round(static_cast<long double>(pose.y) * 1e6L);
    if (!std::isfinite(x) || !std::isfinite(y)) {
        throw std::invalid_argument("visibility coordinate exceeds key range");
    }
    return {x, y};
}

/**
 * @brief Uniform-grid view of retained vertices.
 * @details ReconcileNodes and CreateEdges only need vertices within one merge
 *          or near-set radius. A grid keeps those lookups local instead of
 *          scanning the complete persistent graph for every candidate.
 */
class NodeGrid {
public:
    /** @brief Create buckets whose side is at least one query radius. */
    explicit NodeGrid(double cell_size)
        : cell_size_(std::max(cell_size, 1e-3)) {}

    /** @brief Add one immutable vertex position. */
    void Insert(NodeId id, const Pose2d& pose) {
        buckets_[Bucket(pose)].emplace_back(id, pose);
    }

    /**
     * @brief Visit every vertex whose bucket intersects a query radius.
     * @param[in] pose Query center.
     * @param[in] radius Non-negative query radius, metres.
     * @param[in] visitor Callback receiving (NodeId, Pose2d).
     */
    template <typename Visitor>
    void VisitNear(const Pose2d& pose, double radius, Visitor visitor) const {
        const long long min_x = BucketCoordinate(pose.x - radius);
        const long long max_x = BucketCoordinate(pose.x + radius);
        const long long min_y = BucketCoordinate(pose.y - radius);
        const long long max_y = BucketCoordinate(pose.y + radius);
        std::vector<std::pair<NodeId, Pose2d>> found;
        found.reserve(32);
        for (long long x = min_x; x <= max_x; ++x) {
            for (long long y = min_y; y <= max_y; ++y) {
                const auto bucket = buckets_.find({x, y});
                if (bucket == buckets_.end()) continue;
                for (const auto& entry : bucket->second) {
                    found.push_back(entry);
                }
            }
        }
        /*
         * Restore the NodeId order of the former full-graph scan. This keeps
         * nearest-node ties and similar-direction pruning reproducible while
         * still examining only the local buckets.
         */
        std::sort(found.begin(), found.end(),
                  [](const auto& left, const auto& right) {
                      return left.first < right.first;
                  });
        for (const auto& entry : found) visitor(entry.first, entry.second);
    }

private:
    using BucketKey = std::pair<long long, long long>;

    long long BucketCoordinate(double value) const {
        return static_cast<long long>(std::floor(value / cell_size_));
    }

    BucketKey Bucket(const Pose2d& pose) const {
        return {BucketCoordinate(pose.x), BucketCoordinate(pose.y)};
    }

    double cell_size_;
    std::map<BucketKey, std::vector<std::pair<NodeId, Pose2d>>> buckets_;
};

/**
 * @brief One admitted neighbour used by FAR IsSimilarConnectInDiection.
 */
struct Neighbour {
    Pose2d pose;
    double distance = 0.0;
};

/**
 * @brief Admitted-edge adjacency for local direction pruning.
 */
using Adjacency = std::unordered_map<NodeId, std::vector<Neighbour>>;

/**
 * @brief Accepted map extent used by the corner pass and full refresh.
 */
Bounds2d MapExtent(const perception::MapReadView& view) {
    const auto& map = *view.grid;
    return {map.origin_x(), map.origin_y(),
            map.origin_x() + map.width() * map.resolution(),
            map.origin_y() + map.height() * map.resolution()};
}

Adjacency BuildAdjacency(const VisibilityGraph& graph) {
    Adjacency adjacency;
    adjacency.reserve(graph.nodes.size());
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid) continue;
        adjacency[entry.first.first].push_back(
            {graph.nodes.at(entry.first.second).pose, entry.second.length});
        adjacency[entry.first.second].push_back(
            {graph.nodes.at(entry.first.first).pose, entry.second.length});
    }
    return adjacency;
}

void AddAdjacency(Adjacency* adjacency, NodeId a, const Pose2d& from,
                  NodeId b, const Pose2d& to, double length) {
    (*adjacency)[a].push_back({to, length});
    (*adjacency)[b].push_back({from, length});
}

/**
 * @brief FAR IsSimilarConnectInDiection: a shorter chord wins within 30 deg.
 */
bool HasSimilarShorter(const Adjacency& adjacency, NodeId node,
                       const Pose2d& origin, double dx, double dy,
                       double length) {
    constexpr double kSimilarDirectionCos = 0.866;
    const auto found = adjacency.find(node);
    if (found == adjacency.end()) return false;
    for (const auto& neighbour : found->second) {
        if (neighbour.distance >= length || neighbour.distance <= 1e-9) continue;
        const double cosine =
            ((neighbour.pose.x - origin.x) * dx +
             (neighbour.pose.y - origin.y) * dy) /
            (neighbour.distance * length);
        if (cosine > kSimilarDirectionCos) return true;
    }
    return false;
}

}  // namespace

GraphUpdater::GraphUpdater(GraphUpdaterOptions options)
    : maximum_nodes_(options.maximum_nodes),
      maximum_edge_length_(options.maximum_edge_length),
      confirmation_votes_(options.confirmation_votes),
      merge_margin_(std::max(0.0, options.merge_margin)),
      maximum_connections_(options.maximum_connections),
      surface_(options.surface),
      project_edge_endpoints_(options.project_edge_endpoints),
      use_image_contours_(options.use_image_contours),
      sensor_range_(options.sensor_range) {
    if (!maximum_nodes_ || !std::isfinite(maximum_edge_length_) ||
        maximum_edge_length_ <= 0 || !confirmation_votes_ || confirmation_votes_ > 32 ||
        !std::isfinite(merge_margin_)) {
        throw std::invalid_argument("invalid visibility graph limits");
    }
}

GraphUpdater::GraphUpdater(std::size_t maximum_nodes, double maximum_edge_length,
                           unsigned confirmation_votes, double merge_margin)
    : GraphUpdater(GraphUpdaterOptions{maximum_nodes, maximum_edge_length,
                                       confirmation_votes, merge_margin,
                                       kDefaultMaximumConnections}) {}

void GraphUpdater::Clear() {
    index_.Clear();
    previous_extent_.reset();
    if (dynamic_) {
        dynamic_->ClearFrontierVotes();
        dynamic_->ClearInternav();
    }
}

bool GraphUpdater::IsStale(const perception::MapReadView& view,
                           const VisibilityGraph& graph) const {
    return view.map_epoch < graph.map_epoch ||
           (view.map_epoch == graph.map_epoch &&
            view.geometry_revision < graph.geometry_revision);
}

void GraphUpdater::PublishObservation(const perception::MapReadView& view,
                                      VisibilityGraph* graph) const {
    graph->observation_watermark = view.observation_watermark;
    graph->observation_cut = view.observation_cut;
    graph->observation_baseline = view.observation_baseline;
    graph->observation_recovery_generation = view.observation_recovery_generation;
}

std::vector<EdgeId> GraphUpdater::PendingConfirmations(const VisibilityGraph& graph) {
    std::vector<EdgeId> pending;
    pending.reserve(graph.edges.size());
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid && entry.second.confirmations > 0) {
            pending.push_back(entry.first);
        }
    }
    return pending;
}

GraphUpdater::UpdateContext GraphUpdater::MakeContext(
    const perception::MapReadView& view, const EdgeValidator& validator,
    VisibilityGraph& graph, bool full_refresh, bool reset, GraphUpdateStats* stats) {
    UpdateContext context{view, validator, graph};
    const auto& map = *view.grid;
    context.extent = MapExtent(view);
    context.regions = view.dirty_regions;
    const bool skipped = !reset && view.geometry_revision > graph.geometry_revision &&
                         view.geometry_revision - graph.geometry_revision > 1;
    context.full_refresh = full_refresh || reset || skipped || context.regions.empty();
    if (context.full_refresh) {
        context.regions = {context.extent};
        if (!reset && previous_extent_) context.regions.push_back(*previous_extent_);
    }
    const double halo = validator.safety().options().robot_radius +
                        validator.safety().options().horizontal_margin +
                        2 * map.resolution();
    for (auto& bounds : context.regions) {
        bounds.min_x -= halo;
        bounds.min_y -= halo;
        bounds.max_x += halo;
        bounds.max_y += halo;
        if (!std::isfinite(bounds.min_x) || !std::isfinite(bounds.min_y) ||
            !std::isfinite(bounds.max_x) || !std::isfinite(bounds.max_y)) {
            throw std::invalid_argument("visibility update halo exceeds coordinate range");
        }
    }
    stats->full_refresh = context.full_refresh;
    return context;
}

void GraphUpdater::ReplacePolygons(const UpdateContext& context, const ContourMap& contours) {
    VisibilityGraph& graph = context.graph;
    if (context.full_refresh) {
        graph.polygons.clear();
    } else {
        for (auto it = graph.polygons.begin(); it != graph.polygons.end();) {
            const bool affected = std::any_of(
                context.regions.begin(), context.regions.end(), [&](const auto& region) {
                    return it->second.bounds.Intersects(region);
                });
            if (affected) {
                it = graph.polygons.erase(it);
            } else {
                ++it;
            }
        }
    }
    for (const auto& polygon : contours.polygons) {
        graph.polygons[polygon.id] = polygon;
    }
}

void GraphUpdater::ReconcileNodes(UpdateContext* context,
                                  const std::vector<ContourVertex>& candidates,
                                  GraphUpdateStats* stats) {
    VisibilityGraph& graph = context->graph;
    /*
     * GraphMsger can import vertices above the local monotonic counter.
     * Adopt the imported high-water mark so a later update cannot overwrite
     * an imported identity.
     */
    if (!graph.nodes.empty() && graph.nodes.rbegin()->first >= next_id_) {
        if (graph.nodes.rbegin()->first == std::numeric_limits<NodeId>::max()) {
            throw std::length_error("visibility node identities exhausted");
        }
        next_id_ = graph.nodes.rbegin()->first + 1;
    }
    std::map<PositionKey, ContourVertex> wanted;
    for (const auto& vertex : candidates) wanted[Key(vertex.pose)] = vertex;
    const std::size_t wanted_initial = wanted.size();
    std::set<NodeId> merged_nodes;
    const double merge_distance = merge_margin_ + context->view.grid->resolution();
    NodeGrid merge_grid(merge_distance);
    for (const auto& node : graph.nodes) {
        if (!node.second.navpoint) merge_grid.Insert(node.first, node.second.pose);
    }
    const unsigned finalize_votes =
        dynamic_ ? dynamic_->options().finalize_votes : 1;
    auto observe_node = [&](VisibilityNode* node) {
        if (!node) return;
        if (node->observation_count < std::numeric_limits<unsigned>::max()) {
            ++node->observation_count;
        }
        node->finalized = node->observation_count >= finalize_votes;
    };

    /*
     * A vertex observed at the exact same lattice position is not a moved
     * contour. Letting the positional merge consume it would invalidate every
     * retained edge on each full refresh and leave the graph disconnected.
     */
    std::map<PositionKey, NodeId> unchanged;
    for (const auto& node : graph.nodes) unchanged[Key(node.second.pose)] = node.first;
    std::set<NodeId> exact_matched;
    for (auto it = wanted.begin(); it != wanted.end();) {
        const auto exact = unchanged.find(it->first);
        if (exact != unchanged.end()) {
            /*
             * The vertex already exists at this exact position. Consume the
             * observation and keep the existing identity; leaving it in the
             * wanted map made the creation pass duplicate it.
             */
            VisibilityNode& node = graph.nodes[exact->second];
            if (node.navpoint) {
                ++it;
                continue;
            }
            const ContourDirect direct =
                it->second.pillar ? ContourDirect::kPillar : it->second.direct;
            node.validation_revision = context->view.geometry_revision;
            node.direct = direct;
            node.contour_id = it->second.contour_id;
            node.frontier = it->second.frontier;
            node.boundary = it->second.boundary;
            observe_node(&node);
            node.clear_dumper_count = 0;
            context->observed_nodes.insert(exact->second);
            exact_matched.insert(exact->second);
            it = wanted.erase(it);
            continue;
        }
        NodeId best_id = 0;
        double best_distance = merge_distance;
        merge_grid.VisitNear(
            it->second.pose, merge_distance,
            [&](NodeId id, const Pose2d& pose) {
                if (merged_nodes.count(id)) return;
                const auto found = graph.nodes.find(id);
                if (found == graph.nodes.end() || found->second.navpoint) return;
                const VisibilityNode& node = found->second;
                /*
                 * FAR UpdateNodePosition: identity follows the position and
                 * the free-direction class. Requiring the same component id
                 * broke continuity as a growing contour re-labelled its cells.
                 */
                const bool compatible =
                    project_edge_endpoints_ ||
                    node.direct == it->second.direct ||
                    node.direct == ContourDirect::kUnknown ||
                    it->second.direct == ContourDirect::kUnknown;
                if (!compatible) return;
                const double distance =
                    autonomy::navigation::Distance(pose, it->second.pose);
                if (distance <= best_distance) {
                    best_distance = distance;
                    best_id = id;
                }
            });
        if (!best_id) {
            ++it;
            continue;
        }
        VisibilityNode& node = graph.nodes[best_id];
        node.pose = it->second.pose;
        node.validation_revision = context->view.geometry_revision;
        node.direct = it->second.pillar ? ContourDirect::kPillar : it->second.direct;
        node.contour_id = it->second.contour_id;
        node.frontier = it->second.frontier;
        node.boundary = it->second.boundary;
        observe_node(&node);
        node.clear_dumper_count = 0;
        merge_grid.Insert(best_id, node.pose);
        merged_nodes.insert(best_id);
        context->affected_nodes.insert(best_id);
        context->observed_nodes.insert(best_id);
        it = wanted.erase(it);
    }
    for (auto it = graph.nodes.begin(); it != graph.nodes.end();) {
        const bool affected = context->full_refresh ||
            std::any_of(context->regions.begin(), context->regions.end(),
                        [&](const auto& region) { return region.Contains(it->second.pose); });
        if (it->second.navpoint || !affected || merged_nodes.count(it->first) ||
            exact_matched.count(it->first)) {
            ++it;
            continue;
        }
        const auto matching = wanted.find(Key(it->second.pose));
        if (matching == wanted.end()) {
            /*
             * FAR keeps a missed vertex until ReEvaluateCorner accumulates
             * clear votes. Keep the identity here and let the shared corner
             * pass decide, so a map revision and an observation-only update
             * follow the same state machine.
             */
            context->affected_nodes.insert(it->first);
            ++it;
        } else {
            it->second.validation_revision = context->view.geometry_revision;
            it->second.direct = matching->second.pillar
                                    ? ContourDirect::kPillar
                                    : matching->second.direct;
            it->second.contour_id = matching->second.contour_id;
            it->second.frontier = matching->second.frontier;
            it->second.boundary = matching->second.boundary;
            observe_node(&it->second);
            it->second.clear_dumper_count = 0;
            context->observed_nodes.insert(it->first);
            wanted.erase(matching);
            ++it;
        }
    }
    for (const auto& entry : wanted) {
        if (graph.nodes.size() >= maximum_nodes_) {
            stats->candidate_limit_reached = true;
            break;
        }
        if (next_id_ == std::numeric_limits<NodeId>::max()) {
            throw std::length_error("visibility node identities exhausted");
        }
        const NodeId id = next_id_++;
        const auto& vertex = entry.second;
        VisibilityNode node;
        node.id = id;
        node.pose = vertex.pose;
        node.validation_revision = context->view.geometry_revision;
        node.direct = vertex.pillar ? ContourDirect::kPillar : vertex.direct;
        node.contour_id = vertex.contour_id;
        node.frontier = vertex.frontier;
        node.boundary = vertex.boundary;
        node.observation_count = 1;
        node.finalized = finalize_votes <= 1;
        graph.nodes[id] = node;
        context->created_nodes.insert(id);
        context->observed_nodes.insert(id);
        ++stats->new_nodes;
    }
}

void GraphUpdater::RefreshNodeStates(UpdateContext* context) {
    VisibilityGraph& graph = context->graph;
    const DynamicGraph::Locality locality =
        dynamic_ ? dynamic_->SnapshotLocality() : DynamicGraph::Locality{};
    const double near_distance =
        dynamic_ ? dynamic_->options().near_distance
                 : std::numeric_limits<double>::infinity();
    const double wide_distance =
        dynamic_ ? dynamic_->options().wide_distance
                 : std::numeric_limits<double>::infinity();
    for (auto& entry : graph.nodes) {
        VisibilityNode& node = entry.second;
        const double distance =
            locality.has_robot
                ? std::hypot(node.pose.x - locality.robot.x,
                             node.pose.y - locality.robot.y)
                : 0.0;
        node.near_node = !locality.has_robot || distance <= near_distance;
        node.wide_near = !locality.has_robot || distance <= wide_distance;
        if (node.navpoint) {
            node.active = true;
            continue;
        }
        if (node.active || !context->observed_nodes.count(entry.first) ||
            !node.wide_near) {
            continue;
        }
        /*
         * FAR IsPointNearNewPoints activates a retained vertex only when the
         * current observation touches its neighbourhood. Dirty rectangles are
         * the native equivalent of FAR's new-point counter: a full refresh
         * observes every vertex, while an incremental pass activates only the
         * vertices whose contours were re-measured.
         */
        const bool near_new = std::any_of(
            context->regions.begin(), context->regions.end(),
            [&](const Bounds2d& region) { return region.Contains(node.pose); });
        if (near_new) node.active = true;
    }
}

void GraphUpdater::ReevaluateCorners(
    UpdateContext* context, const std::vector<OrderedContour>& contours,
    GraphUpdateStats* stats) {
    VisibilityGraph& graph = context->graph;
    std::set<NodeId> matched;
    for (const auto& contour : contours) {
        matched.insert(contour.nodes.begin(), contour.nodes.end());
    }
    const DynamicGraph::Locality locality =
        dynamic_ ? dynamic_->SnapshotLocality() : DynamicGraph::Locality{};
    const double range =
        dynamic_ ? dynamic_->options().wide_distance
                 : std::numeric_limits<double>::infinity();
    const unsigned clear_votes =
        dynamic_ ? dynamic_->options().clear_votes : kDefaultClearVotes;
    const double pad = context->view.grid->resolution();
    for (auto it = graph.nodes.begin(); it != graph.nodes.end();) {
        VisibilityNode& node = it->second;
        const bool outside_window =
            node.pose.x < context->extent.min_x - pad ||
            node.pose.y < context->extent.min_y - pad ||
            node.pose.x > context->extent.max_x + pad ||
            node.pose.y > context->extent.max_y + pad;
        if (outside_window) {
            context->affected_nodes.insert(it->first);
            it = graph.nodes.erase(it);
            ++stats->removed_nodes;
            continue;
        }
        if (node.boundary || node.navpoint) {
            node.clear_dumper_count = 0;
            ++it;
            continue;
        }
        if (matched.count(it->first)) {
            node.clear_dumper_count = 0;
            ++it;
            continue;
        }
        /*
         * Without a robot pose there is no extend-match neighbourhood, so a
         * missing observation cannot age a vertex. A window shrink still
         * removes out-of-extent vertices above.
         */
        if (!locality.has_robot) {
            ++it;
            continue;
        }
        const double distance = std::hypot(
            node.pose.x - locality.robot.x, node.pose.y - locality.robot.y);
        if (distance > range) {
            ++it;
            continue;
        }
        if (++node.clear_dumper_count > clear_votes) {
            context->affected_nodes.insert(it->first);
            it = graph.nodes.erase(it);
            ++stats->removed_nodes;
            continue;
        }
        context->affected_nodes.insert(it->first);
        ++it;
    }
}

std::vector<OrderedContour> GraphUpdater::AnnotateSurfaces(VisibilityGraph* graph) const {
    auto contours = ContourGraph::Build(*graph);
    for (const auto& contour : contours) {
        for (std::size_t index = 0; index < contour.nodes.size(); ++index) {
            VisibilityNode& node = graph->nodes.at(contour.nodes[index]);
            node.surface = ContourGraph::SurfaceAt(contour, index, surface_);
            if (contour.pillar) continue;
            const ContourDirect classified =
                ContourGraph::ClassifyConvexity(contour, index, node.surface, surface_);
            if (classified != ContourDirect::kUnknown) node.direct = classified;
        }
    }
    return contours;
}

std::set<EdgeId> GraphUpdater::CollectAffectedEdges(UpdateContext* context) {
    VisibilityGraph& graph = context->graph;
    std::set<EdgeId> affected;
    if (context->full_refresh) {
        /*
         * Every retained edge is considered, even if its padded bounds lie
         * outside a shrunken window or an intermediate delta was not delivered.
         */
        for (const auto& entry : graph.edges) affected.insert(entry.first);
    } else {
        for (const auto& region : context->regions) {
            const auto edges = index_.Query(region);
            affected.insert(edges.begin(), edges.end());
        }
    }
    for (auto it = graph.edges.begin(); it != graph.edges.end();) {
        if (context->affected_nodes.count(it->first.first) ||
            context->affected_nodes.count(it->first.second)) {
            index_.Erase(it->first);
            if (graph.nodes.count(it->first.first) && graph.nodes.count(it->first.second)) {
                affected.insert(it->first);
                ++it;
                continue;
            }
            affected.erase(it->first);
            it = graph.edges.erase(it);
        } else {
            ++it;
        }
    }
    return affected;
}

void GraphUpdater::RefreshAffectedEdges(UpdateContext* context,
                                        const std::set<EdgeId>& affected,
                                        const std::vector<OrderedContour>& contours,
                                        GraphUpdateStats* stats) {
    VisibilityGraph& graph = context->graph;
    const auto& map = *context->view.grid;
    const double chord_step = map.resolution() > 0 ? map.resolution()
                                                   : kMinimumChordSampleStep;
    EdgeAdmission admission(&graph, contours, context->validator, terrain_, dynamic_,
                            confirmation_votes_, chord_step, surface_,
                            context->has_scan_overlay ? 0.0 : map.resolution());
    for (const auto& id : affected) {
        VisibilityEdge& edge = graph.edges.at(id);
        const bool had_admission = edge.valid;
        const Pose2d& from = graph.nodes.at(id.first).pose;
        const Pose2d& to = graph.nodes.at(id.second).pose;
        auto checked = admission.Validate(id.first, from, id.second, to);
        const bool geometric = checked.valid;
        admission.ApplyVotes(&checked, geometric, &edge, context->new_observation);
        index_.Insert(checked);
        admission.ApplyTrajectory(&checked, from, to);
        ++stats->revalidated_edges;
        if (had_admission && !checked.valid) ++stats->invalidated_edges;
        if (!had_admission && checked.valid) ++stats->reconnected_edges;
        if (!checked.valid && checked.confirmations > 0) ++stats->pending_edges;
        edge = checked;
    }
}

void GraphUpdater::CreateEdges(UpdateContext* context,
                               const std::vector<OrderedContour>& contours,
                               GraphUpdateStats* stats) {
    VisibilityGraph& graph = context->graph;
    const auto& map = *context->view.grid;
    const double chord_step = map.resolution() > 0 ? map.resolution()
                                                   : kMinimumChordSampleStep;
    EdgeAdmission admission(&graph, contours, context->validator, terrain_, dynamic_,
                            confirmation_votes_, chord_step, surface_,
                            project_edge_endpoints_ && !context->has_scan_overlay
                                ? map.resolution() : 0.0);

    /*
     * FAR IsSimilarConnectInDiection works on the admitted neighbourhood; one
     * adjacency snapshot keeps the check linear instead of scanning the graph.
     */
    Adjacency adjacency = BuildAdjacency(graph);
    const DynamicGraph::Locality locality =
        dynamic_ ? dynamic_->SnapshotLocality() : DynamicGraph::Locality{};
    auto in_local = [&](const Pose2d& pose) {
        if (!dynamic_ || !locality.has_robot) return true;
        return std::hypot(pose.x - locality.robot.x, pose.y - locality.robot.y) <=
               locality.near_distance;
    };
    const double search_radius = std::max(
        map.resolution(),
        (dynamic_ && locality.has_robot)
            ? std::min(maximum_edge_length_, locality.near_distance)
            : maximum_edge_length_);
    NodeGrid node_grid(search_radius);
    for (const auto& node : graph.nodes) {
        node_grid.Insert(node.first, node.second.pose);
    }
    for (const NodeId id : context->created_nodes) {
        const auto created = graph.nodes.find(id);
        if (created == graph.nodes.end()) continue;
        /*
         * FAR connects a fresh vertex to its neighbourhood, not to every
         * retained vertex. Sorting by chord length keeps contour shortcuts and
         * the nearest free-space links while bounding memory.
         */
        const Pose2d& from_pose = created->second.pose;
        std::vector<std::pair<double, NodeId>> candidates;
        candidates.reserve(64);
        node_grid.VisitNear(from_pose, search_radius,
                            [&](NodeId other_id, const Pose2d& other_pose) {
            if (id == other_id || graph.edges.count(EdgeKey(id, other_id))) return;

            /*
             * FAR UpdateGlobalNearNodes: a fresh vertex only reaches its near
             * set; farther vertices connect through the retained graph.
             */
            if (!in_local(other_pose)) return;
            const VisibilityNode& other = graph.nodes.at(other_id);
            if (!other.active && !other.boundary && !other.navpoint) return;
            const double distance =
                autonomy::navigation::Distance(from_pose, other_pose);
            if (distance > maximum_edge_length_) return;
            candidates.push_back({distance, other_id});
        });
        if (maximum_connections_ && candidates.size() > maximum_connections_) {
            std::nth_element(candidates.begin(),
                             candidates.begin() + maximum_connections_,
                             candidates.end());
            candidates.resize(maximum_connections_);
        }
        for (const auto& candidate : candidates) {
            const NodeId other_id = candidate.second;
            const auto key = EdgeKey(id, other_id);
            if (graph.edges.count(key)) continue;
            const Pose2d& from = from_pose;
            const Pose2d& to = graph.nodes.at(other_id).pose;
            auto edge = admission.Validate(id, from, other_id, to);
            const bool geometric = edge.valid;
            edge.confirmations = 0;
            edge.rejections = 0;
            admission.ApplyVotes(&edge, geometric);
            admission.ApplyTrajectory(&edge, from, to);

            /*
             * FAR IsSimilarConnectInDiection: keep the shorter chord of a
             * similar direction, but never prune a contour connection.
             */
            const double length = candidate.first;
            if (edge.valid && !edge.contour_edge &&
                (HasSimilarShorter(adjacency, id, from, to.x - from.x,
                                   to.y - from.y, length) ||
                 HasSimilarShorter(adjacency, other_id, to, from.x - to.x,
                                   from.y - to.y, length))) {
                continue;
            }
            if (!edge.valid && edge.confirmations > 0) ++stats->pending_edges;
            index_.Insert(edge);
            graph.edges[key] = edge;
            if (edge.valid) {
                AddAdjacency(&adjacency, id, from, other_id, to, length);
            }
            ++stats->new_edges;
        }
    }
}

void GraphUpdater::ReconnectNearbyNodes(UpdateContext* context,
                                        const std::vector<OrderedContour>& contours,
                                        GraphUpdateStats* stats) {
    if (!dynamic_) return;
    VisibilityGraph& graph = context->graph;
    const auto& map = *context->view.grid;
    const double chord_step = map.resolution() > 0 ? map.resolution()
                                                   : kMinimumChordSampleStep;
    EdgeAdmission admission(&graph, contours, context->validator, terrain_, dynamic_,
                            confirmation_votes_, chord_step, surface_,
                            project_edge_endpoints_ && !context->has_scan_overlay
                                ? map.resolution() : 0.0);
    const DynamicGraph::Locality locality = dynamic_->SnapshotLocality();
    if (!locality.has_robot) return;
    /*
     * FAR UpdateNavGraph re-evaluates every pair in near_nav_nodes_, while
     * existing links to farther nodes are refreshed separately. Native mode
     * bounds that work to vertices touched by this observation, so a rolling
     * map never becomes a complete graph rebuild.
     */
    std::set<NodeId> changed;
    changed.insert(context->created_nodes.begin(), context->created_nodes.end());
    changed.insert(context->affected_nodes.begin(), context->affected_nodes.end());
    changed.insert(context->observed_nodes.begin(), context->observed_nodes.end());
    if (changed.empty()) return;
    struct NearNode {
        NodeId id = 0;
        Pose2d pose;
    };
    std::vector<NearNode> near;
    near.reserve(graph.nodes.size());
    NodeGrid near_grid(locality.near_distance);
    for (const auto& entry : graph.nodes) {
        const VisibilityNode& node = entry.second;
        if (std::hypot(node.pose.x - locality.robot.x,
                       node.pose.y - locality.robot.y) > locality.near_distance)
            continue;
        if (!node.active && !node.boundary && !node.navpoint) continue;
        near.push_back({entry.first, entry.second.pose});
        near_grid.Insert(entry.first, entry.second.pose);
    }
    const double search_radius =
        std::min(maximum_edge_length_, locality.near_distance);
    Adjacency adjacency = BuildAdjacency(graph);
    for (const auto& a : near) {
        if (!changed.count(a.id)) continue;
        std::vector<std::pair<double, NodeId>> candidates;
        candidates.reserve(64);
        near_grid.VisitNear(a.pose, search_radius,
                            [&](NodeId id, const Pose2d& pose) {
            if (id == a.id || graph.edges.count(EdgeKey(a.id, id))) return;
            const VisibilityNode& other = graph.nodes.at(id);
            if (!other.active && !other.boundary && !other.navpoint) return;
            const double distance = autonomy::navigation::Distance(a.pose, pose);
            if (distance > maximum_edge_length_) return;
            candidates.push_back({distance, id});
        });
        std::sort(candidates.begin(), candidates.end());
        const std::size_t fanout = std::min(
            maximum_connections_ ? maximum_connections_ : kDefaultReconnectConnections,
            kDefaultReconnectConnections);
        if (candidates.size() > fanout) {
            candidates.resize(fanout);
        }
        for (const auto& candidate : candidates) {
            const NodeId b = candidate.second;
            const auto key = EdgeKey(a.id, b);
            if (graph.edges.count(key)) continue;
            const Pose2d& from = a.pose;
            const Pose2d& to = graph.nodes.at(b).pose;
            auto edge = admission.Validate(a.id, from, b, to);
            const bool geometric = edge.valid;
            edge.confirmations = 0;
            edge.rejections = 0;
            admission.ApplyVotes(&edge, geometric);
            admission.ApplyTrajectory(&edge, from, to);
            const double length = candidate.first;
            if (!edge.valid) continue;
            if (!edge.contour_edge &&
                (HasSimilarShorter(adjacency, a.id, from, to.x - from.x,
                                   to.y - from.y, length) ||
                 HasSimilarShorter(adjacency, b, to, from.x - to.x,
                                   from.y - to.y, length))) {
                continue;
            }
            index_.Insert(edge);
            graph.edges[key] = edge;
            AddAdjacency(&adjacency, a.id, from, b, to, length);
            ++stats->new_edges;
        }
    }
}

void GraphUpdater::AgePendingVotes(UpdateContext* context,
                                   const std::vector<OrderedContour>& contours,
                                   const std::vector<EdgeId>& pending_before,
                                   GraphUpdateStats* stats) {
    VisibilityGraph& graph = context->graph;
    const auto& map = *context->view.grid;
    const double chord_step = map.resolution() > 0 ? map.resolution()
                                                   : kMinimumChordSampleStep;
    EdgeAdmission admission(&graph, contours, context->validator, terrain_, dynamic_,
                            confirmation_votes_, chord_step, surface_,
                            project_edge_endpoints_ && !context->has_scan_overlay
                                ? map.resolution() : 0.0);
    std::vector<EdgeId> pending;
    pending.reserve(pending_before.size());
    for (const auto& id : pending_before) {
        const auto edge = graph.edges.find(id);
        if (edge != graph.edges.end() && !edge->second.valid) pending.push_back(id);
    }
    stats->pending_edges = 0;
    for (const auto& id : pending) {
        VisibilityEdge& edge = graph.edges.at(id);
        const Pose2d& from = graph.nodes.at(id.first).pose;
        const Pose2d& to = graph.nodes.at(id.second).pose;
        auto checked = admission.Validate(id.first, from, id.second, to);
        const bool geometric = checked.valid;
        admission.ApplyVotes(&checked, geometric, &edge, context->new_observation);
        if (checked.valid) ++stats->reconnected_edges;
        admission.ApplyTrajectory(&checked, from, to);
        if (!checked.valid) ++stats->pending_edges;
        index_.Insert(checked);
        edge = checked;
    }
}

void GraphUpdater::ConnectContourChains(UpdateContext* context,
                                        const std::vector<OrderedContour>& contours) {
    VisibilityGraph& graph = context->graph;
    if (context->view.grid == nullptr) return;
    const auto& map = *context->view.grid;
    const bool allow_unknown = context->validator.safety().options().allow_unknown;
    std::size_t created = 0;
    for (const auto& contour : contours) {
        const std::size_t count = contour.nodes.size();
        if (count < 2) continue;
        for (std::size_t index = 0; index < count; ++index) {
            const NodeId a = contour.nodes[index];
            const NodeId b = contour.nodes[(index + 1) % count];
            if (a == b) continue;
            const auto first = graph.nodes.find(a);
            const auto second = graph.nodes.find(b);
            if (first == graph.nodes.end() || second == graph.nodes.end()) continue;
            const EdgeId key = EdgeKey(a, b);
            if (graph.edges.count(key)) continue;
            const Pose2d& from = first->second.pose;
            const Pose2d& to = second->second.pose;
            if (!PolygonGeometry::SegmentClear(from, to, graph.polygons, map,
                                               allow_unknown, false)) {
                continue;
            }
            VisibilityEdge edge = context->validator.PolygonOnly(a, from, b, to);
            edge.valid = true;
            edge.contour_candidate = true;
            edge.contour_edge = true;
            edge.confirmations = 1;
            index_.Insert(edge);
            graph.edges[key] = edge;
            ++created;
        }
    }
}

void GraphUpdater::EnforceTopTwoContourConnections(UpdateContext* context) {
    VisibilityGraph& graph = context->graph;
    std::map<NodeId, std::vector<EdgeId>> incident;
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid || !entry.second.contour_edge) continue;
        incident[entry.first.first].push_back(entry.first);
        incident[entry.first.second].push_back(entry.first);
    }
    for (auto& node : incident) {
        auto& ids = node.second;
        if (ids.size() <= 2) continue;

        /*
         * FAR TopTwoContourConnector: keep the two strongest voted chains.
         */
        std::sort(ids.begin(), ids.end(), [&](const EdgeId& left, const EdgeId& right) {
            const auto& first = graph.edges.at(left);
            const auto& second = graph.edges.at(right);
            /*
             * The outline chain is the routing backbone FAR builds with
             * AddPolygonContour, so it outranks a shortcut that merely carries
             * more observation votes.
             */
            if (first.contour_edge != second.contour_edge) {
                return first.contour_edge;
            }
            const unsigned first_votes = first.contour_candidate
                                             ? first.contour_sum : first.vote_sum;
            const unsigned second_votes = second.contour_candidate
                                              ? second.contour_sum : second.vote_sum;
            if (first_votes != second_votes) return first_votes > second_votes;
            return first.length < second.length;
        });
        for (std::size_t index = 2; index < ids.size(); ++index) {
            auto& edge = graph.edges.at(ids[index]);
            edge.valid = false;
            index_.Insert(edge);
        }
    }
}

void GraphUpdater::PublishStats(const VisibilityGraph& graph, GraphUpdateStats* stats) {
    for (const auto& entry : graph.edges) {
        const VisibilityEdge& edge = entry.second;
        if (!edge.valid) continue;
        if (edge.contour_edge) ++stats->contour_edges;
        if (edge.trajectory_edge) ++stats->trajectory_edges;
        if (edge.terrain_checked) ++stats->terrain_checked_edges;
    }
    for (const auto& entry : graph.nodes) {
        const VisibilityNode& node = entry.second;
        if (node.active) ++stats->active_nodes;
        if (node.near_node) ++stats->near_nodes;
        if (node.wide_near) ++stats->wide_nodes;
        if (node.covered) ++stats->covered_nodes;
        if (node.finalized) ++stats->finalized_nodes;
    }
}

GraphUpdateStats GraphUpdater::Update(const perception::MapReadView& view,
                                      const EdgeValidator& validator,
                                      VisibilityGraph& graph, bool full_refresh,
                                      const std::optional<Pose2d>& robot,
                                      bool scan_overlay_changed, bool has_scan_overlay,
                                      bool new_scan_sample) {
    GraphUpdateStats stats;
    if (IsStale(view, graph)) return stats;
    const bool reset = graph.map_epoch != view.map_epoch;
    const bool geometry_changed = reset || graph.geometry_revision != view.geometry_revision;
    const bool new_observation = geometry_changed || new_scan_sample ||
        (view.observation_cut.Covers(graph.observation_cut) &&
         !(view.observation_cut == graph.observation_cut));
    auto pending_before = new_observation ? PendingConfirmations(graph) : std::vector<EdgeId>{};
    if (!geometry_changed && !full_refresh && !scan_overlay_changed) {
        UpdateContext context{view, validator, graph};
        context.extent = MapExtent(view);
        context.new_observation = true;
        context.has_scan_overlay = has_scan_overlay;
        /*
         * FAR inserts internavigation points from robot travel even when the
         * map revision is unchanged. The geometry-first fast path must still
         * grow the navpoint trail and connect it to the local graph.
         */
        InsertInternav(&context, robot, &stats);
        const bool navpoint_added = !context.created_nodes.empty();
        const std::vector<OrderedContour> contours =
            (navpoint_added || !pending_before.empty() || robot)
                ? ContourGraph::Build(graph) : std::vector<OrderedContour>{};
        ReevaluateCorners(&context, contours, &stats);
        for (auto edge = graph.edges.begin(); edge != graph.edges.end();) {
            if (graph.nodes.count(edge->first.first) &&
                graph.nodes.count(edge->first.second)) {
                ++edge;
                continue;
            }
            index_.Erase(edge->first);
            edge = graph.edges.erase(edge);
        }
        RefreshNodeStates(&context);
        if (navpoint_added) {
            CreateEdges(&context, contours, &stats);
            ReconnectNearbyNodes(&context, contours, &stats);
        }
        if (!pending_before.empty()) {
            AgePendingVotes(&context, contours, pending_before, &stats);
        }
        if (navpoint_added || !pending_before.empty()) {
            ConnectContourChains(&context, contours);
            EnforceTopTwoContourConnections(&context);
        }
        PublishStats(graph, &stats);
        if (new_observation || navpoint_added) {
            graph.observation_revision = ++observation_revision_;
        }
        PublishObservation(view, &graph);
        return stats;
    }
    auto context = MakeContext(view, validator, graph, full_refresh,
                               reset, &stats);
    context.new_observation = new_observation;
    context.has_scan_overlay = has_scan_overlay;
    if (reset) {
        graph = {};
        Clear();
    }
    const bool far_parity = project_edge_endpoints_;
    /*
     * FAR Fig. 2 keeps a dense contour: the polygon follows the measured
     * surface vertex by vertex and only the near-collinear runs are dropped.
     * The routing vertices below are derived from that same dense polygon, so
     * the lattice epsilon stays for the native extractor.
     */
    double simplify_epsilon =
        far_parity ? kFarContourSimplifyFactor * view.grid->resolution() : -1.0;
    /*
     * Diagnostic override used to calibrate the contour scale against the
     * connectivity of the derived graph. Unset in production.
     */
    if (const char* eps = std::getenv("AUTONOMY_FAR_CONTOUR_EPS")) {
        simplify_epsilon = std::atof(eps);
    }
    const int dilation_cells =
        far_parity ? std::max(1, static_cast<int>(std::ceil(
                        kFarContourDilationMeters / view.grid->resolution())))
                   : 0;
    ContourMap contour_map;
    if (robot && use_image_contours_) {
        ContourDetectorOptions detector_options;
        detector_options.voxel_size = view.grid->resolution();
        detector_options.sensor_range = sensor_range_;
        contour_map.polygons = ContourDetector{detector_options}.Detect(view, *robot);
    } else {
        contour_map = ContourPolygonExtractor{}.Extract(
            view, context.regions, validator, robot, simplify_epsilon, dilation_cells,
            far_parity);
    }
    if (far_parity && robot) {
        auto boundary = BoundaryHandler::Extract(
            view, robot, kFarContourSimplifyFactor * view.grid->resolution());
        std::uint64_t next_id = 1;
        for (const auto& polygon : contour_map.polygons) {
            next_id = std::max(next_id, polygon.id + 1);
        }
        for (auto& polygon : boundary) {
            polygon.id = next_id++;
            contour_map.polygons.push_back(std::move(polygon));
        }
    }
    ContourMap associated = contour_map;
    if (far_parity && !associated.polygons.empty()) {
        /*
         * FAR matches the current contour set against the retained one; reuse
         * the previous identity when the centroids stay close so vertex
         * identities survive across frames.
         */
        std::map<std::uint64_t, Pose2d> previous_centroids;
        for (const auto& entry : graph.polygons) {
            previous_centroids[entry.first] = PolygonGeometry::Centroid(entry.second.vertices);
        }
        std::set<std::uint64_t> used;
        const double match_radius = std::max(1.0, 2.0 * merge_margin_);
        std::uint64_t next_free = 1;
        for (auto& polygon : associated.polygons) {
            std::uint64_t best_id = 0;
            double best = match_radius;
            for (const auto& entry : previous_centroids) {
                if (used.count(entry.first)) continue;
                const double distance =
                    autonomy::navigation::Distance(entry.second,
                                                   PolygonGeometry::Centroid(polygon.vertices));
                if (distance <= best) {
                    best = distance;
                    best_id = entry.first;
                }
            }
            if (best_id) {
                polygon.id = best_id;
                used.insert(best_id);
                continue;
            }
            while (used.count(next_free) || graph.polygons.count(next_free)) ++next_free;
            polygon.id = next_free;
            used.insert(next_free);
        }
    }
    ReplacePolygons(context, associated);
    ReconcileNodes(&context,
                   ObstacleContour{}.Extract(
                       view, context.regions, validator, associated.polygons,
                       far_parity ? 0.0 : -1.0, true, far_parity ? 8 : 1),
                   &stats);
    InsertInternav(&context, robot, &stats);
    const auto contours = AnnotateSurfaces(&graph);
    ReevaluateCorners(&context, contours, &stats);
    if (dynamic_) {
        for (const NodeId id : context.observed_nodes) {
            const auto node = graph.nodes.find(id);
            if (node == graph.nodes.end()) continue;
            node->second.frontier =
                dynamic_->UpdateFrontier(id, node->second.frontier);
        }
    }

    /*
     * FAR IsFrontierNode: a contour vertex only stays a frontier when its
     * polygon perimeter clears frontier_perimeter.
     */
    const double frontier_perimeter =
        dynamic_ ? dynamic_->options().frontier_perimeter : 2.0;
    for (auto& entry : graph.nodes) {
        VisibilityNode& node = entry.second;
        if (!node.frontier || !node.contour_id) continue;
        const auto polygon = graph.polygons.find(node.contour_id);
        if (polygon != graph.polygons.end() &&
            polygon->second.perimeter < frontier_perimeter) {
            node.frontier = false;
        }
    }
    /*
     * FAR UpdateGlobalNearNodes runs before edge growth so a fresh vertex is
     * already in the near set when it looks for neighbours.
     */
    RefreshNodeStates(&context);
    const auto affected = CollectAffectedEdges(&context);
    RefreshAffectedEdges(&context, affected, contours, &stats);
    /*
     * Lay the contour backbone first. CreateEdges ranks candidate neighbours by
     * chord length; without the chain links already present, the whole fanout
     * budget goes to the vertices next to a node on its own wall and the graph
     * never reaches across open space.
     */
    ConnectContourChains(&context, contours);
    CreateEdges(&context, contours, &stats);
    /*
     * CreateEdges already visited every near neighbourhood when the whole
     * graph is new. Reconnection is only needed for a retained vertex whose
     * surroundings changed, which keeps the first full build within budget.
     */
    if (context.created_nodes.size() < graph.nodes.size()) {
        ReconnectNearbyNodes(&context, contours, &stats);
    }
    pending_before.erase(
        std::remove_if(pending_before.begin(), pending_before.end(),
                       [&](const auto& id) { return affected.count(id) != 0; }),
        pending_before.end());
    if (new_observation) AgePendingVotes(&context, contours, pending_before, &stats);
    EnforceTopTwoContourConnections(&context);
    /*
     * FAR is_active/is_covered state is evaluated after the edge set is final.
     * A contour node is covered when it is close to the robot/navpoint or the
     * corresponding navpoint edge lies inside its surface wedge. This is the
     * native counterpart of IsNodeFullyCovered; routing remains separately
     * validated.
     */
    const double match_distance =
        std::max(merge_margin_, view.grid->resolution());
    std::map<NodeId, std::vector<NodeId>> navpoint_links;
    std::vector<Pose2d> coverage_anchors;
    if (robot) coverage_anchors.push_back(*robot);
    for (const auto& entry : graph.nodes) {
        if (entry.second.navpoint) {
            coverage_anchors.push_back(entry.second.pose);
        }
    }
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid) continue;
        const auto first = graph.nodes.find(entry.first.first);
        const auto second = graph.nodes.find(entry.first.second);
        if (first == graph.nodes.end() || second == graph.nodes.end()) continue;
        if (first->second.navpoint) navpoint_links[entry.first.second].push_back(entry.first.first);
        if (second->second.navpoint) navpoint_links[entry.first.first].push_back(entry.first.second);
    }
    for (auto& entry : graph.nodes) {
        VisibilityNode& node = entry.second;
        if (node.navpoint) {
            node.covered = true;
            continue;
        }
        bool covered = false;
        for (const auto& anchor : coverage_anchors) {
            const double distance =
                autonomy::navigation::Distance(node.pose, anchor);
            if (distance <= match_distance) {
                covered = true;
                break;
            }
            if (node.surface.valid &&
                ContourGraph::Covers(node.surface, node.direct,
                                     anchor.x - node.pose.x,
                                     anchor.y - node.pose.y, distance, surface_)) {
                covered = true;
                break;
            }
        }
        if (!covered) {
            for (const NodeId nav_id : navpoint_links[entry.first]) {
                const auto nav = graph.nodes.find(nav_id);
                if (nav == graph.nodes.end()) continue;
                const double distance =
                    autonomy::navigation::Distance(node.pose, nav->second.pose);
                if (node.surface.valid &&
                    ContourGraph::Covers(node.surface, node.direct,
                                         nav->second.pose.x - node.pose.x,
                                         nav->second.pose.y - node.pose.y,
                                         distance, surface_)) {
                    covered = true;
                    break;
                }
            }
        }
        node.covered = covered;
    }
    /*
     * FAR coverage is established through odom/navpoint connections. Native
     * graphs do not persist a separate odom node, so propagate the locally
     * observed coverage over valid graph edges for two bounded hops. This
     * supplies the missing local evidence without turning coverage into a
     * global connected-component flag.
     */
    for (unsigned pass = 0; pass < kDefaultCoveragePasses; ++pass) {
        std::set<NodeId> add;
        for (const auto& entry : graph.edges) {
            if (!entry.second.valid) continue;
            const auto first = graph.nodes.find(entry.first.first);
            const auto second = graph.nodes.find(entry.first.second);
            if (first == graph.nodes.end() || second == graph.nodes.end()) continue;
            if (autonomy::navigation::Distance(first->second.pose, second->second.pose) >
                kDefaultCoverageRadius) {
                continue;
            }
            if (first->second.covered && !second->second.covered) {
                add.insert(entry.first.second);
            }
            if (second->second.covered && !first->second.covered) {
                add.insert(entry.first.first);
            }
        }
        if (add.empty()) break;
        for (const NodeId id : add) graph.nodes.at(id).covered = true;
    }
    graph.map_epoch = view.map_epoch;
    graph.geometry_revision = view.geometry_revision;
    if (new_observation || scan_overlay_changed || full_refresh) {
        graph.observation_revision = ++observation_revision_;
    }
    PublishObservation(view, &graph);
    PublishStats(graph, &stats);
    previous_extent_ = context.extent;
    return stats;
}

void GraphUpdater::InsertInternav(UpdateContext* context,
                                  const std::optional<Pose2d>& robot,
                                  GraphUpdateStats* stats) {
    if (!context || !stats || !robot || !dynamic_) return;
    if (!project_edge_endpoints_ && !use_image_contours_ &&
        !context->has_scan_overlay) {
        return;
    }
    /*
     * FAR IsInterNavpointNecessary compares against kNearDist (robot_dim),
     * which is surface.near_distance in the route planner.
     */
    if (!dynamic_->IsInternavNecessary(surface_.near_distance)) return;
    VisibilityGraph& graph = context->graph;
    if (graph.nodes.size() >= maximum_nodes_) {
        stats->candidate_limit_reached = true;
        return;
    }
    if (next_id_ == std::numeric_limits<NodeId>::max()) {
        throw std::length_error("visibility node identities exhausted");
    }
    const NodeId id = next_id_++;
    VisibilityNode node;
    node.id = id;
    node.pose = *robot;
    node.validation_revision = context->view.geometry_revision;
    node.navpoint = true;
    node.active = true;
    node.covered = true;
    node.finalized = true;
    node.observation_count = 1;
    graph.nodes[id] = node;
    dynamic_->CommitInternav(*robot, id);
    context->created_nodes.insert(id);
    context->observed_nodes.insert(id);
    ++stats->new_nodes;
    ++stats->new_navpoints;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
