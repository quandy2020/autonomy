/* Copyright 2026 The Openbot Authors. */
/** @file graph_updater.cpp
 * @brief Update contour vertices and affected visibility edges while retaining identities.
 * @details One update is an ordered pipeline: admit the snapshot, reconcile
 *          polygons and vertices, refresh affected chords, grow the new
 *          neighbourhood, then age pending votes. Each stage is a named
 *          private step so the invariants stay reviewable in isolation.
 */
#include "autonomy/planning/planner/vista/graph_updater.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>

#include "autonomy/planning/planner/vista/contour_polygon.hpp"
#include "autonomy/planning/planner/vista/far_contour_detector.hpp"

namespace autonomy::planning::planner::vista {
namespace {

/** @brief Micrometer lattice key that survives rolling window shifts. */
using PositionKey = std::pair<long double, long double>;

/** @brief Match contour coordinates across rolling grid windows. */
PositionKey Key(const Pose2d& pose) {
    const long double x = std::round(static_cast<long double>(pose.x) * 1e6L);
    const long double y = std::round(static_cast<long double>(pose.y) * 1e6L);
    if (!std::isfinite(x) || !std::isfinite(y)) {
        throw std::invalid_argument("visibility coordinate exceeds key range");
    }
    return {x, y};
}

/**
 * @brief Admit or reject one candidate chord against the current snapshot.
 * @details Owns the polygon, contour and terrain checks plus the FAR vote
 *          policy, so the graph pass only sequences observations.
 */
class EdgeAdmission {
public:
    EdgeAdmission(VisibilityGraph* graph, const std::vector<OrderedContour>& contours,
                  const EdgeValidator& validator, const TerrainPlanner* terrain,
                  DynamicGraph* dynamic, unsigned confirmation_votes,
                  double chord_sample_step, const SurfaceOptions& surface,
                  double project_distance)
        : graph_(graph), contours_(contours), validator_(validator), terrain_(terrain),
          dynamic_(dynamic), confirmation_votes_(confirmation_votes),
          chord_sample_step_(chord_sample_step), surface_(surface),
          project_distance_(project_distance) {}

    /** @brief Validate one chord, including contour and terrain evidence. */
    VisibilityEdge Validate(NodeId a, const Pose2d& from, NodeId b, const Pose2d& to) const {
        const auto& node_a = graph_->nodes.at(a);
        const auto& node_b = graph_->nodes.at(b);
        const bool chain_eligible =
            node_a.contour_id && node_a.contour_id == node_b.contour_id &&
            node_a.direct != ContourDirect::kPillar;
        // FAR connects contour chains through polygon checks; the occupancy
        // sweep is skipped for these chords so a ring vertex can reach its
        // neighbour on the mapped edge.
        auto checked = (project_distance_ > 0.0 && chain_eligible)
                           ? validator_.PolygonOnly(a, from, b, to)
                           : validator_.Validate(a, from, b, to, project_distance_);
        const auto& map = validator_.safety().map();
        const double length = autonomy::navigation::Distance(from, to);
        Pose2d check_from = from;
        Pose2d check_to = to;
        if (project_distance_ > 0.0 && length > 1e-9) {
            const double trim = std::min(0.4 * length, project_distance_);
            if (length > 2.0 * trim) {
                const double ux = (to.x - from.x) / length;
                const double uy = (to.y - from.y) / length;
                check_from = {from.x + ux * trim, from.y + uy * trim, from.yaw};
                check_to = {to.x - ux * trim, to.y - uy * trim, to.yaw};
            }
        }
        if (checked.valid &&
            !SegmentClearOfPolygons(check_from, check_to, graph_->polygons, map,
                                    validator_.safety().options().allow_unknown,
                                    !(project_distance_ > 0.0 && chain_eligible))) {
            checked.valid = false;
        }
        // FAR IsConvexConnect and IsInDirectConstraint: two concave vertices
        // never connect, and every contour vertex only leaves within its two
        // surface wedges. Free nodes (start, goal, navpoints) carry no surface
        // and therefore bypass both rules.
        if (checked.valid && node_a.surface.valid && node_b.surface.valid &&
            node_a.direct == ContourDirect::kConcave &&
            node_b.direct == ContourDirect::kConcave) {
            checked.valid = false;
        }
        if (checked.valid && node_a.surface.valid) {
            const double distance = autonomy::navigation::Distance(from, to);
            const double noise = ContourOrdering::AngleNoiseForDistance(
                distance, surface_.near_distance, surface_.angle_noise);
            if (!ContourOrdering::LeavesSurface(to.x - from.x, to.y - from.y,
                                                node_a.surface, node_a.direct,
                                                std::cos(noise))) {
                checked.valid = false;
            }
        }
        if (checked.valid && node_b.surface.valid) {
            const double distance = autonomy::navigation::Distance(from, to);
            const double noise = ContourOrdering::AngleNoiseForDistance(
                distance, surface_.near_distance, surface_.angle_noise);
            if (!ContourOrdering::LeavesSurface(from.x - to.x, from.y - to.y,
                                                node_b.surface, node_b.direct,
                                                std::cos(noise))) {
                checked.valid = false;
            }
        }
        if (node_a.contour_id && node_a.contour_id == node_b.contour_id &&
            node_a.direct != ContourDirect::kPillar) {
            checked.contour_candidate = true;
            const double near_distance =
                dynamic_ ? dynamic_->options().near_distance : kDefaultNearDistance;
            for (const auto& contour : contours_) {
                if (contour.id != node_a.contour_id) continue;
                checked.contour_edge =
                    ContourOrdering::ChainWithinChord(contour, a, b, near_distance);
                break;
            }
        }
        if (terrain_ && terrain_->HasEvidence()) {
            checked.terrain_checked = true;
            if (checked.valid && !terrain_->SegmentFeasible(from, to)) checked.valid = false;
            checked.vertical_clearance = MinimumVerticalClearance(from, to);
        }
        return checked;
    }

    /** @brief Apply one geometric observation to the FAR vote window. */
    void ApplyVotes(VisibilityEdge* edge, bool geometric, bool had_admission) const {
        if (dynamic_) {
            dynamic_->RecordVote(edge, geometric);
            edge->valid = dynamic_->VoteMajority(*edge, false);
            if (edge->contour_candidate) {
                // FAR contour_votes: an independent strict-majority window
                // decides whether the contour shortcut is kept.
                dynamic_->RecordContourVote(edge, geometric && edge->contour_edge);
                if (!dynamic_->ContourMajority(*edge, true)) edge->valid = false;
            }
            return;
        } else {
            const unsigned confirmations = edge->confirmations;
            const unsigned rejections = edge->rejections;
            edge->confirmations = geometric ? confirmations + 1 : 0;
            edge->rejections = geometric ? 0 : rejections + 1;
        }
        edge->valid = geometric && edge->confirmations >= confirmation_votes_;
        (void)had_admission;
    }

    /** @brief Keep a chord admitted while it stays inside the driven corridor. */
    void ApplyTrajectory(VisibilityEdge* edge, const Pose2d& from, const Pose2d& to) const {
        if (!dynamic_ || !dynamic_->InTrajectoryCorridor(from, to)) return;
        edge->trajectory_edge = true;
        edge->valid = true;
    }

private:
    /** @brief Sample measured floor-to-ceiling gaps along one chord. */
    double MinimumVerticalClearance(const Pose2d& from, const Pose2d& to) const {
        const double length = autonomy::navigation::Distance(from, to);
        const int samples = std::max(1, static_cast<int>(std::ceil(length / chord_sample_step_)));
        double minimum = std::numeric_limits<double>::infinity();
        for (int i = 0; i <= samples; ++i) {
            const double t = static_cast<double>(i) / samples;
            minimum = std::min(minimum, terrain_->VerticalClearance(
                {from.x + (to.x - from.x) * t, from.y + (to.y - from.y) * t, 0.0}));
        }
        return minimum;
    }

    VisibilityGraph* graph_;  ///< Graph providing polygons and node metadata.
    const std::vector<OrderedContour>& contours_;  ///< Ordered chains of this pass.
    const EdgeValidator& validator_;  ///< Snapshot-bound geometry checks.
    const TerrainPlanner* terrain_;  ///< Optional measured terrain evidence.
    DynamicGraph* dynamic_;  ///< Optional vote and corridor policy.
    unsigned confirmation_votes_;  ///< Valid observations required for admission.
    double chord_sample_step_;  ///< Terrain sampling step, metres.
    SurfaceOptions surface_;  ///< FAR contour geometry constants.
    double project_distance_ = 0.0;  ///< FAR ReprojectEdge trim, metres.
};

/** @brief World-space centroid of a closed polygon. */
Pose2d PolygonCentroid(const std::vector<Pose2d>& vertices) {
    double x = 0.0;
    double y = 0.0;
    for (const auto& vertex : vertices) {
        x += vertex.x;
        y += vertex.y;
    }
    const double count = std::max<std::size_t>(1, vertices.size());
    return {x / count, y / count, 0.0};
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
      use_image_contours_(options.use_image_contours) {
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
    if (dynamic_) dynamic_->ClearFrontierVotes();
}

bool GraphUpdater::IsStale(const perception::MapReadView& view,
                           const VisibilityGraph& graph) const {
    return view.map_epoch < graph.map_epoch ||
           (view.map_epoch == graph.map_epoch &&
            view.geometry_revision < graph.geometry_revision);
}

bool GraphUpdater::VotesNeedAgeing(const VisibilityGraph& graph) const {
    return std::any_of(graph.edges.begin(), graph.edges.end(), [](const auto& entry) {
        return entry.second.valid && entry.second.rejections > 0;
    });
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
    context.extent = {map.origin_x(), map.origin_y(),
                      map.origin_x() + map.width() * map.resolution(),
                      map.origin_y() + map.height() * map.resolution()};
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
    std::map<PositionKey, ContourVertex> wanted;
    for (const auto& vertex : candidates) wanted[Key(vertex.pose)] = vertex;
    const std::size_t wanted_initial = wanted.size();
    std::set<NodeId> merged_nodes;
    const double merge_distance = merge_margin_ + context->view.grid->resolution();
    // A vertex observed at the exact same lattice position is not a moved
    // contour. Letting the positional merge consume it would invalidate every
    // retained edge on each full refresh and leave the graph disconnected.
    std::map<PositionKey, NodeId> unchanged;
    for (const auto& node : graph.nodes) unchanged[Key(node.second.pose)] = node.first;
    std::set<NodeId> exact_matched;
    for (auto it = wanted.begin(); it != wanted.end();) {
        const auto exact = unchanged.find(it->first);
        if (exact != unchanged.end()) {
            // The vertex already exists at this exact position. Consume the
            // observation and keep the existing identity; leaving it in the
            // wanted map made the creation pass duplicate it.
            VisibilityNode& node = graph.nodes[exact->second];
            const ContourDirect direct =
                it->second.pillar ? ContourDirect::kPillar : it->second.direct;
            node.validation_revision = context->view.geometry_revision;
            node.direct = direct;
            node.contour_id = it->second.contour_id;
            node.frontier = it->second.frontier;
            node.boundary = it->second.boundary;
            context->observed_nodes.insert(exact->second);
            exact_matched.insert(exact->second);
            it = wanted.erase(it);
            continue;
        }
        NodeId best_id = 0;
        double best_distance = merge_distance;
        for (const auto& node : graph.nodes) {
            // FAR UpdateNodePosition: identity follows the position and the
            // free-direction class. Requiring the same component id broke
            // continuity as a growing contour re-labelled its cells.
            const bool compatible =
                project_edge_endpoints_ ||
                node.second.direct == it->second.direct ||
                node.second.direct == ContourDirect::kUnknown ||
                it->second.direct == ContourDirect::kUnknown;
            if (!compatible) continue;
            const double distance =
                autonomy::navigation::Distance(node.second.pose, it->second.pose);
            if (distance <= best_distance) {
                best_distance = distance;
                best_id = node.first;
            }
        }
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
        merged_nodes.insert(best_id);
        context->affected_nodes.insert(best_id);
        context->observed_nodes.insert(best_id);
        it = wanted.erase(it);
    }
    for (auto it = graph.nodes.begin(); it != graph.nodes.end();) {
        const bool affected = context->full_refresh ||
            std::any_of(context->regions.begin(), context->regions.end(),
                        [&](const auto& region) { return region.Contains(it->second.pose); });
        if (!affected || merged_nodes.count(it->first) ||
            exact_matched.count(it->first)) {
            ++it;
            continue;
        }
        const auto matching = wanted.find(Key(it->second.pose));
        if (matching == wanted.end()) {
            context->affected_nodes.insert(it->first);
            it = graph.nodes.erase(it);
            ++stats->removed_nodes;
        } else {
            it->second.validation_revision = context->view.geometry_revision;
            it->second.direct = matching->second.pillar
                                    ? ContourDirect::kPillar
                                    : matching->second.direct;
            it->second.contour_id = matching->second.contour_id;
            it->second.frontier = matching->second.frontier;
            it->second.boundary = matching->second.boundary;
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
        graph.nodes[id] = {id, vertex.pose, context->view.geometry_revision,
                           vertex.pillar ? ContourDirect::kPillar : vertex.direct,
                           vertex.contour_id, vertex.frontier, vertex.boundary};
        context->created_nodes.insert(id);
        context->observed_nodes.insert(id);
        ++stats->new_nodes;
    }
}


std::vector<OrderedContour> GraphUpdater::AnnotateSurfaces(VisibilityGraph* graph) const {
    auto contours = ContourOrdering::Build(*graph);
    for (const auto& contour : contours) {
        for (std::size_t index = 0; index < contour.nodes.size(); ++index) {
            VisibilityNode& node = graph->nodes.at(contour.nodes[index]);
            node.surface = ContourOrdering::SurfaceAt(contour, index, surface_);
            if (contour.pillar) continue;
            const ContourDirect classified =
                ContourOrdering::ClassifyConvexity(contour, index, node.surface, surface_);
            if (classified != ContourDirect::kUnknown) node.direct = classified;
        }
    }
    return contours;
}

std::set<EdgeId> GraphUpdater::CollectAffectedEdges(UpdateContext* context) {
    VisibilityGraph& graph = context->graph;
    std::set<EdgeId> affected;
    if (context->full_refresh) {
        // Every retained edge is considered, even if its padded bounds lie
        // outside a shrunken window or an intermediate delta was not delivered.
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
                            project_edge_endpoints_ ? map.resolution() : 0.0);
    for (const auto& id : affected) {
        VisibilityEdge& edge = graph.edges.at(id);
        const bool had_admission = edge.valid;
        const Pose2d& from = graph.nodes.at(id.first).pose;
        const Pose2d& to = graph.nodes.at(id.second).pose;
        auto checked = admission.Validate(id.first, from, id.second, to);
        const bool geometric = checked.valid;
        checked.confirmations = edge.confirmations;
        checked.rejections = edge.rejections;
        admission.ApplyVotes(&checked, geometric, had_admission);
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
                            project_edge_endpoints_ ? map.resolution() : 0.0);
    // FAR IsSimilarConnectInDiection works on the admitted neighbourhood; one
    // adjacency snapshot keeps the check linear instead of scanning the graph.
    struct Neighbour {
        Pose2d pose;
        double distance = 0.0;
    };
    std::map<NodeId, std::vector<Neighbour>> adjacency;
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid) continue;
        adjacency[entry.first.first].push_back(
            {graph.nodes.at(entry.first.second).pose, entry.second.length});
        adjacency[entry.first.second].push_back(
            {graph.nodes.at(entry.first.first).pose, entry.second.length});
    }
    constexpr double kSimilarDirectionCos = 0.866;  // cos(30 deg)
    auto has_similar_shorter = [&](NodeId node, const Pose2d& origin, double dx, double dy,
                                   double length) {
        for (const auto& neighbour : adjacency[node]) {
            if (neighbour.distance >= length || neighbour.distance <= 1e-9) continue;
            const double cosine =
                ((neighbour.pose.x - origin.x) * dx +
                 (neighbour.pose.y - origin.y) * dy) /
                (neighbour.distance * length);
            if (cosine > kSimilarDirectionCos) return true;
        }
        return false;
    };
    for (const NodeId id : context->created_nodes) {
        // FAR connects a fresh vertex to its neighbourhood, not to every
        // retained vertex. Sorting by chord length keeps contour shortcuts and
        // the nearest free-space links while bounding memory.
        std::vector<std::pair<double, NodeId>> candidates;
        candidates.reserve(graph.nodes.size());
        for (const auto& other : graph.nodes) {
            if (id == other.first || graph.edges.count(EdgeKey(id, other.first))) continue;
            // FAR UpdateGlobalNearNodes: a fresh vertex only reaches its near
            // set; farther vertices connect through the retained graph.
            if (dynamic_ && !dynamic_->InLocalRange(other.second.pose)) continue;
            const double distance =
                autonomy::navigation::Distance(graph.nodes.at(id).pose, other.second.pose);
            if (distance > maximum_edge_length_) continue;
            candidates.push_back({distance, other.first});
        }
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
            const Pose2d& from = graph.nodes.at(id).pose;
            const Pose2d& to = graph.nodes.at(other_id).pose;
            auto edge = admission.Validate(id, from, other_id, to);
            const bool geometric = edge.valid;
            edge.confirmations = 0;
            edge.rejections = 0;
            admission.ApplyVotes(&edge, geometric, false);
            admission.ApplyTrajectory(&edge, from, to);
            // FAR IsSimilarConnectInDiection: keep the shorter chord of a
            // similar direction, but never prune a contour connection.
            const double length = candidate.first;
            if (edge.valid && !edge.contour_edge &&
                (has_similar_shorter(id, from, to.x - from.x, to.y - from.y, length) ||
                 has_similar_shorter(other_id, to, from.x - to.x, from.y - to.y, length))) {
                continue;
            }
            if (!edge.valid && edge.confirmations > 0) ++stats->pending_edges;
            index_.Insert(edge);
            graph.edges[key] = edge;
            if (edge.valid) {
                adjacency[id].push_back({to, length});
                adjacency[other_id].push_back({from, length});
            }
            ++stats->new_edges;
        }
    }
}

void GraphUpdater::ReconnectNearbyNodes(UpdateContext* context,
                                        const std::vector<OrderedContour>& contours,
                                        GraphUpdateStats* stats) {
    if (!project_edge_endpoints_) return;
    VisibilityGraph& graph = context->graph;
    const auto& map = *context->view.grid;
    const double chord_step = map.resolution() > 0 ? map.resolution()
                                                   : kMinimumChordSampleStep;
    EdgeAdmission admission(&graph, contours, context->validator, terrain_, dynamic_,
                            confirmation_votes_, chord_step, surface_,
                            map.resolution());
    std::vector<NodeId> near;
    near.reserve(graph.nodes.size());
    for (const auto& entry : graph.nodes) {
        if (dynamic_ && !dynamic_->InLocalRange(entry.second.pose)) continue;
        near.push_back(entry.first);
    }
    for (const NodeId a : near) {
        std::vector<std::pair<double, NodeId>> candidates;
        for (const NodeId b : near) {
            if (a == b || graph.edges.count(EdgeKey(a, b))) continue;
            const double distance = autonomy::navigation::Distance(
                graph.nodes.at(a).pose, graph.nodes.at(b).pose);
            if (distance > maximum_edge_length_) continue;
            candidates.push_back({distance, b});
        }
        if (maximum_connections_ && candidates.size() > maximum_connections_) {
            std::nth_element(candidates.begin(),
                             candidates.begin() + maximum_connections_,
                             candidates.end());
            candidates.resize(maximum_connections_);
        }
        for (const auto& candidate : candidates) {
            const NodeId b = candidate.second;
            const auto key = EdgeKey(a, b);
            if (graph.edges.count(key)) continue;
            const Pose2d& from = graph.nodes.at(a).pose;
            const Pose2d& to = graph.nodes.at(b).pose;
            auto edge = admission.Validate(a, from, b, to);
            const bool geometric = edge.valid;
            edge.confirmations = 0;
            edge.rejections = 0;
            admission.ApplyVotes(&edge, geometric, false);
            admission.ApplyTrajectory(&edge, from, to);
            if (!edge.valid) continue;
            index_.Insert(edge);
            graph.edges[key] = edge;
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
                            project_edge_endpoints_ ? map.resolution() : 0.0);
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
        checked.confirmations = edge.confirmations;
        checked.rejections = edge.rejections;
        admission.ApplyVotes(&checked, geometric, edge.valid);
        admission.ApplyTrajectory(&checked, from, to);
        if (!checked.valid) ++stats->pending_edges;
        index_.Insert(checked);
        edge = checked;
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
        // FAR TopTwoContourConnector: keep the two strongest voted chains.
        std::sort(ids.begin(), ids.end(), [&](const EdgeId& left, const EdgeId& right) {
            const auto& first = graph.edges.at(left);
            const auto& second = graph.edges.at(right);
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
}

GraphUpdateStats GraphUpdater::Update(const perception::MapReadView& view,
                                      const EdgeValidator& validator,
                                      VisibilityGraph& graph, bool full_refresh,
                                      const std::optional<Pose2d>& robot) {
    GraphUpdateStats stats;
    if (IsStale(view, graph)) return stats;
    const bool reset = graph.map_epoch != view.map_epoch;
    if (!reset && !full_refresh && VotesNeedAgeing(graph)) {
        // FAR votes mature per planning cycle, not per map delta: a retained
        // edge must keep draining its rejection window on an unchanged map.
        full_refresh = true;
    }
    if (!reset && !full_refresh && graph.geometry_revision == view.geometry_revision) {
        PublishObservation(view, &graph);
        return stats;
    }
    const auto pending_before = PendingConfirmations(graph);
    auto context = MakeContext(view, validator, graph, full_refresh, reset, &stats);
    if (reset) {
        graph = {};
        Clear();
    }
    const bool far_parity = project_edge_endpoints_;
    const double simplify_epsilon =
        far_parity ? kFarContourSimplifyFactor * view.grid->resolution() : -1.0;
    const int dilation_cells =
        far_parity ? std::max(1, static_cast<int>(std::ceil(
                        kFarContourDilationMeters / view.grid->resolution())))
                   : 0;
    ContourMap contour_map;
    if (far_parity && robot && use_image_contours_) {
        // Native port of FAR ContourDetector: image-domain findContours with
        // approxPolyDP and the topology filter, centred on the robot.
        FarContourDetectorOptions detector_options;
        detector_options.voxel_size = view.grid->resolution();
        contour_map.polygons = FarContourDetector{detector_options}.Detect(view, *robot);
    } else {
        contour_map = ContourPolygonExtractor{}.Extract(
            view, context.regions, validator, robot, simplify_epsilon, dilation_cells,
            far_parity);
    }
    ContourMap associated = contour_map;
    if (far_parity && !associated.polygons.empty()) {
        // FAR matches the current contour set against the retained one; reuse
        // the previous identity when the centroids stay close so vertex
        // identities survive across frames.
        std::map<std::uint64_t, Pose2d> previous_centroids;
        for (const auto& entry : graph.polygons) {
            previous_centroids[entry.first] = PolygonCentroid(entry.second.vertices);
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
                                                   PolygonCentroid(polygon.vertices));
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
    const auto contours = AnnotateSurfaces(&graph);
    if (dynamic_) {
        for (const NodeId id : context.observed_nodes) {
            auto& node = graph.nodes.at(id);
            node.frontier = dynamic_->UpdateFrontier(id, node.frontier);
        }
    }
    // FAR IsFrontierNode: a contour vertex only stays a frontier when its
    // polygon perimeter clears frontier_perimeter.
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
    const auto affected = CollectAffectedEdges(&context);
    RefreshAffectedEdges(&context, affected, contours, &stats);
    CreateEdges(&context, contours, &stats);
    ReconnectNearbyNodes(&context, contours, &stats);
    AgePendingVotes(&context, contours, pending_before, &stats);
    EnforceTopTwoContourConnections(&context);
    graph.map_epoch = view.map_epoch;
    graph.geometry_revision = view.geometry_revision;
    PublishObservation(view, &graph);
    PublishStats(graph, &stats);
    previous_extent_ = context.extent;
    return stats;
}

}  // namespace autonomy::planning::planner::vista
