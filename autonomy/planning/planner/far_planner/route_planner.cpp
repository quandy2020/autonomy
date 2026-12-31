/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0.
 */
#include "autonomy/planning/planner/far_planner/route_planner.hpp"
#include "autonomy/common/logging.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/common/navigation/safety.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"
#include "autonomy/planning/planner/far_planner/contour/contour_graph.hpp"
#include "autonomy/planning/planner/far_planner/planning/route_encoder.hpp"
#include "autonomy/planning/planner/far_planner/perception/terrain_ingress.hpp"
#include "autonomy/planning/planner/far_planner/route_protocol.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

void ValidateView(const perception::MapReadView& map) {
    if (!map.grid || !map.map_epoch || !map.geometry_revision) {
        throw std::invalid_argument("FAR map view is incomplete");
    }
    if (map.frame_id.empty() || map.frame_id != map.grid->frame_id()) {
        throw std::invalid_argument("FAR map frame is inconsistent");
    }
}

automsgs::msgs::geometry_msgs::Graph MakeVisibility(
    const std::vector<NavigationNode::SharedPtr>& navigation_graph,
    const std::string& frame_id) {
    automsgs::msgs::geometry_msgs::Graph graph;
    graph.mutable_header()->set_frame_id(frame_id);
    graph.mutable_nodes()->Reserve(static_cast<int>(navigation_graph.size()));
    for (const auto& navigation_node : navigation_graph) {
        if (!navigation_node || navigation_node->is_odometry) {
            continue;
        }
        auto* node = graph.add_nodes();
        node->mutable_header()->set_frame_id(frame_id);
        node->set_id(static_cast<std::uint32_t>(navigation_node->id));
        node->set_freetype(static_cast<std::uint32_t>(navigation_node->free_direction));
        node->mutable_position()->set_x(navigation_node->position.x());
        node->mutable_position()->set_y(navigation_node->position.y());
        node->mutable_position()->set_z(navigation_node->position.z());
        node->set_is_covered(navigation_node->is_covered);
        node->set_is_frontier(navigation_node->is_frontier);
        node->set_is_navpoint(navigation_node->is_navigation_point);
        node->set_is_boundary(navigation_node->is_boundary);
        auto* first = node->add_surface_dirs();
        first->set_x(navigation_node->surface_directions.first.x());
        first->set_y(navigation_node->surface_directions.first.y());
        first->set_z(navigation_node->surface_directions.first.z());
        auto* second = node->add_surface_dirs();
        second->set_x(navigation_node->surface_directions.second.x());
        second->set_y(navigation_node->surface_directions.second.y());
        second->set_z(navigation_node->surface_directions.second.z());
        for (const auto& connected_node : navigation_node->connected_nodes) {
            if (!connected_node || connected_node->is_odometry) {
                continue;
            }
            node->add_connect_nodes(static_cast<std::uint32_t>(connected_node->id));
        }
        for (const auto& connected_node : navigation_node->polygon_connections) {
            if (!connected_node || connected_node->is_odometry) {
                continue;
            }
            node->add_poly_connects(static_cast<std::uint32_t>(connected_node->id));
        }
        for (const auto& connected_node : navigation_node->contour_connections) {
            if (!connected_node || connected_node->is_odometry) {
                continue;
            }
            node->add_contour_connects(static_cast<std::uint32_t>(connected_node->id));
        }
        for (const auto& connected_node : navigation_node->trajectory_connections) {
            if (!connected_node || connected_node->is_odometry) {
                continue;
            }
            node->add_trajectory_connects(static_cast<std::uint32_t>(connected_node->id));
        }
    }
    graph.set_size(static_cast<std::uint32_t>(graph.nodes_size()));
    return graph;
}

automsgs::msgs::visualization_msgs::PolygonArray MakePolygons(const std::string& frame_id) {
    automsgs::msgs::visualization_msgs::PolygonArray polygons;
    polygons.mutable_header()->set_frame_id(frame_id);
    polygons.mutable_polygons()->Reserve(
        static_cast<int>(ContourGraph::contour_polygons.size()));
    polygons.mutable_labels()->Reserve(
        static_cast<int>(ContourGraph::contour_polygons.size()));
    for (const auto& polygon : ContourGraph::contour_polygons) {
        if (!polygon) {
            continue;
        }
        auto* stamped = polygons.add_polygons();
        stamped->mutable_header()->set_frame_id(frame_id);
        stamped->mutable_polygon()->mutable_points()->Reserve(
            static_cast<int>(polygon->vertices.size()));
        for (const auto& vertex : polygon->vertices) {
            auto* point = stamped->mutable_polygon()->add_points();
            point->set_x(vertex.x());
            point->set_y(vertex.y());
            point->set_z(vertex.z());
        }
        std::uint32_t label = 0;
        if (polygon->is_pillar) {
            label |= kPolygonPillar;
        }
        if (polygon->is_robot_inside) {
            label |= kPolygonHole | kPolygonRobotInside;
        }
        polygons.add_labels(label);
    }
    return polygons;
}

struct CachedRouteState {
    std::shared_ptr<const autonomy::navigation::GridMap> grid;
    double robot_radius = 0.0;
    double horizontal_margin = 0.0;
    double robot_height = 0.0;
    double vertical_margin = 0.0;
    double max_floor_step = 0.0;
    bool allow_unknown = false;
    std::shared_ptr<autonomy::navigation::GeometrySafety> safety;
    std::optional<autonomy::navigation::Pose2d> last_refresh_start;
    std::uint64_t last_refresh_rev = 0;
};

std::mutex& RouteCacheMutex() {
    static std::mutex m;
    return m;
}

std::unordered_map<const FarRoutePlanner*, CachedRouteState>& RouteCaches() {
    static std::unordered_map<const FarRoutePlanner*, CachedRouteState> caches;
    return caches;
}

std::shared_ptr<autonomy::navigation::GeometrySafety> GetCachedSafety(
    const FarRoutePlanner* owner,
    const std::shared_ptr<const autonomy::navigation::GridMap>& grid,
    const autonomy::navigation::SafetyOptions& opts) {
    if (!grid) return nullptr;
    std::lock_guard<std::mutex> lock(RouteCacheMutex());
    auto& entry = RouteCaches()[owner];
    if (entry.safety && entry.grid == grid &&
        entry.robot_radius == opts.robot_radius &&
        entry.horizontal_margin == opts.horizontal_margin &&
        entry.robot_height == opts.robot_height &&
        entry.vertical_margin == opts.vertical_margin &&
        entry.max_floor_step == opts.max_floor_step &&
        entry.allow_unknown == opts.allow_unknown) {
        return entry.safety;
    }
    entry.grid = grid;
    entry.robot_radius = opts.robot_radius;
    entry.horizontal_margin = opts.horizontal_margin;
    entry.robot_height = opts.robot_height;
    entry.vertical_margin = opts.vertical_margin;
    entry.max_floor_step = opts.max_floor_step;
    entry.allow_unknown = opts.allow_unknown;
    entry.safety = std::make_shared<autonomy::navigation::GeometrySafety>(grid, opts);
    return entry.safety;
}

std::optional<FarRoute> BuildSafeGridFallbackRoute(
    const perception::MapReadView& map,
    const autonomy::navigation::GeometrySafety& safety,
    const autonomy::navigation::Pose2d& start,
    const autonomy::navigation::Pose2d& goal,
    const std::function<bool()>& canceled,
    std::uint64_t observation_revision) {
    if (!map.grid || (canceled && canceled())) return std::nullopt;
    const auto& grid = *map.grid;
    const auto start_cell = grid.WorldToCell(start);
    const auto goal_cell = grid.WorldToCell(goal);
    if (!start_cell || !goal_cell) return std::nullopt;

    std::vector<autonomy::navigation::Pose2d> waypoints;
    if (safety.VerifySegment(start, goal).safe) {
        waypoints.push_back(start);
        if (autonomy::navigation::Distance(start, goal) > 1e-4) {
            waypoints.push_back(goal);
        }
    } else {
        const std::size_t total = grid.size();
        const std::size_t start_idx = grid.Index(start_cell->x, start_cell->y);
        const std::size_t goal_idx = grid.Index(goal_cell->x, goal_cell->y);
        std::vector<double> g_score(total, std::numeric_limits<double>::infinity());
        std::vector<std::size_t> came_from(total, total);
        std::vector<std::uint8_t> closed(total, 0);
        struct OpenNode {
            double f;
            std::size_t index;
            bool operator>(const OpenNode& other) const { return f > other.f; }
        };
        std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>> open;
        auto heuristic = [&](int x, int y) {
            return std::hypot(static_cast<double>(goal_cell->x - x),
                              static_cast<double>(goal_cell->y - y)) *
                   grid.resolution();
        };
        g_score[start_idx] = 0.0;
        open.push({heuristic(start_cell->x, start_cell->y), start_idx});

        constexpr std::array<int, 8> kDx = {-1, 1, 0, 0, -1, -1, 1, 1};
        constexpr std::array<int, 8> kDy = {0, 0, -1, 1, -1, 1, -1, 1};
        bool found = false;
        while (!open.empty()) {
            if (canceled && canceled()) return std::nullopt;
            const auto current = open.top();
            open.pop();
            if (closed[current.index]) continue;
            closed[current.index] = 1;
            if (current.index == goal_idx) {
                found = true;
                break;
            }
            const auto c = grid.FromIndex(current.index);
            const auto c_pose = grid.CellCenter(c.x, c.y);
            for (std::size_t d = 0; d < 8; ++d) {
                const int nx = c.x + kDx[d];
                const int ny = c.y + kDy[d];
                if (!grid.Contains(nx, ny)) continue;
                const std::size_t n_idx = grid.Index(nx, ny);
                if (closed[n_idx]) continue;
                const auto n_pose = grid.CellCenter(nx, ny);
                if (n_idx != goal_idx && !safety.VerifyPose(n_pose).safe) continue;
                if (!safety.VerifySegment(c_pose, n_pose).safe) continue;
                const double step = std::hypot(static_cast<double>(kDx[d]),
                                               static_cast<double>(kDy[d])) *
                                    grid.resolution();
                const double tentative = g_score[current.index] + step;
                if (tentative < g_score[n_idx]) {
                    came_from[n_idx] = current.index;
                    g_score[n_idx] = tentative;
                    open.push({tentative + heuristic(nx, ny), n_idx});
                }
            }
        }
        if (!found) return std::nullopt;

        std::vector<autonomy::navigation::Pose2d> raw;
        for (std::size_t cur = goal_idx; cur != total; cur = came_from[cur]) {
            const auto cell = grid.FromIndex(cur);
            raw.push_back(grid.CellCenter(cell.x, cell.y));
            if (cur == start_idx) break;
        }
        std::reverse(raw.begin(), raw.end());
        raw.front() = start;
        raw.back() = goal;

        // Greedy line-of-sight shortcutting under GeometrySafety.
        waypoints.push_back(raw.front());
        std::size_t anchor = 0;
        while (anchor + 1 < raw.size()) {
            std::size_t next = anchor + 1;
            for (std::size_t cand = raw.size() - 1; cand > anchor + 1; --cand) {
                if (safety.VerifySegment(raw[anchor], raw[cand]).safe) {
                    next = cand;
                    break;
                }
            }
            waypoints.push_back(raw[next]);
            anchor = next;
        }
    }

    FarRoute route;
    route.map_epoch = map.map_epoch;
    route.geometry_revision = map.geometry_revision;
    route.evidence = RouteProtocol::MakeGraphEvidence(map);
    route.observation_revision = observation_revision;
    route.goal_pose = RouteProtocol::RoutePose(goal, map.frame_id);
    route.path.mutable_header()->set_frame_id(map.frame_id);
    for (std::size_t i = 0; i < waypoints.size(); ++i) {
        auto pose = waypoints[i];
        if (i + 1 == waypoints.size()) {
            pose.yaw = goal.yaw;
        } else {
            pose.yaw = autonomy::common::math::Vec2d(
                           waypoints[i + 1].x - pose.x,
                           waypoints[i + 1].y - pose.y)
                           .Angle();
        }
        if (i > 0) {
            route.length += autonomy::navigation::Distance(waypoints[i - 1], pose);
        }
        RouteProtocol::AppendPathPose(&route.path, pose, map.frame_id);
    }
    if (!safety.VerifyPath(RouteProtocol::ToNavigationPath(route.path)).safe) {
        return std::nullopt;
    }
    route.success = route.path.poses_size() >= 1;
    route.attempted = false;
    route.execution_verified = false;
    return route;
}

}  // namespace

FarRoutePlanner::FarRoutePlanner(RoutePlannerOptions options)
    : options_(std::move(options)) {
    options_.goal_adjust_radius = std::max(0.0, options_.goal_adjust_radius);
    allow_unknown_ = options_.safety.allow_unknown;
    scheduler_.Initialize(MakeSchedulerOptions());
    graph_ = std::make_shared<automsgs::msgs::geometry_msgs::Graph>();
    polygons_ = std::make_shared<automsgs::msgs::visualization_msgs::PolygonArray>();
}

FarRoutePlanner::FarRoutePlanner(autonomy::navigation::SafetyOptions safety)
    : FarRoutePlanner(RoutePlannerOptions{std::move(safety)}) {}

FarRoutePlanner::~FarRoutePlanner() {
    std::lock_guard<std::mutex> lock(RouteCacheMutex());
    RouteCaches().erase(this);
}

SchedulerOptions FarRoutePlanner::MakeSchedulerOptions() const {
    SchedulerOptions params;
    const double radius = std::max(0.05, options_.safety.robot_radius);
    params.robot_diameter = static_cast<float>(
        options_.robot_diameter > 0.0 ? options_.robot_diameter : std::max(0.2, 2.0 * radius));
    params.vehicle_height = static_cast<float>(
        options_.safety.robot_height > 0 ? options_.safety.robot_height : 0.75);
    params.voxel_dim = static_cast<float>(
        options_.voxel_dim > 0 ? options_.voxel_dim
                               : (options_.scan.voxel_size > 0 ? options_.scan.voxel_size
                                                              : params.voxel_dim));
    params.sensor_range = static_cast<float>(
        options_.sensor_range > 0 ? options_.sensor_range : 30.0);
    params.terrain_range = static_cast<float>(
        options_.terrain_range > 0 ? options_.terrain_range
                                   : (options_.scan.terrain_range > 0 ? options_.scan.terrain_range
                                                                     : 15.0));
    params.terrain_range = std::min(params.terrain_range, params.sensor_range);
    params.local_planner_range = 5.0f;
    params.is_static_env = options_.is_static_env;
    params.is_visual_opencv = false;
    params.is_debug_output = false;
    params.world_frame = options_.world_frame.empty() ? "map" : options_.world_frame;
    params.is_attempt_autoswitch = true;
    params.is_multi_layer = options_.is_multi_layer;
    params.goal_adjust_radius = static_cast<float>(options_.goal_adjust_radius);
    params.path_momentum_thred = static_cast<int>(
        options_.momentum_threshold > 0 ? options_.momentum_threshold : 3);
    params.momentum_distance = static_cast<float>(
        options_.momentum_distance > 0.0 ? options_.momentum_distance : 0.0);
    params.converge_dist = static_cast<float>(
        options_.converge_dist > 0.0 ? options_.converge_dist : 0.5);
    params.floor_height = static_cast<float>(
        options_.scan.ceil_height > 0 ? options_.scan.ceil_height : 2.5);
    params.is_pub_boundary = options_.is_pub_boundary;
    return params;
}

std::string FarRoutePlanner::WorldFrame() const {
    if (map_ && !map_->frame_id.empty()) return map_->frame_id;
    if (!options_.world_frame.empty()) return options_.world_frame;
    return "map";
}

void FarRoutePlanner::ApplyWorldFrame(const std::string& frame_id) const {
    if (frame_id.empty()) return;
    options_.world_frame = frame_id;
    scheduler_.SetWorldFrame(frame_id);
}

void FarRoutePlanner::RefreshGraph() const {
    scheduler_.UpdateGraph();
    ++observation_revision_;
    ready_ = scheduler_.GraphReady();
    if (map_) PublishSnapshot(*map_);
}

float FarRoutePlanner::ResolveHeight(std::optional<double> z) const {
    if (z && std::isfinite(*z) && std::abs(*z) > 1e-4) {
        return static_cast<float>(*z);
    }
    return scheduler_.params().vehicle_height;
}

void FarRoutePlanner::IngestRobot(const autonomy::navigation::Pose2d& pose, std::optional<double> robot_z) const {
    const auto heading = autonomy::common::math::Vec2d::CreateUnitVec2d(pose.yaw);
    scheduler_.IngestOdom(Point3D(static_cast<float>(pose.x),
                               static_cast<float>(pose.y),
                               ResolveHeight(robot_z)),
                       Point3D(static_cast<float>(heading.x()),
                               static_cast<float>(heading.y()), 0.f),
                       WorldFrame());
}

void FarRoutePlanner::IngestOdomSample(const automsgs::msgs::nav_msgs::Odometry& odom) const {
    const auto pose = RouteProtocol::PlanarPose(odom.pose().pose());
    const auto heading = autonomy::common::math::Vec2d::CreateUnitVec2d(pose.yaw);
    scheduler_.IngestOdom(Point3D(static_cast<float>(pose.x),
                               static_cast<float>(pose.y),
                               ResolveHeight(odom.pose().pose().pose().position().z())),
                       Point3D(static_cast<float>(heading.x()),
                               static_cast<float>(heading.y()), 0.f),
                       odom.header().frame_id());
}

pcl::PointCloud<pcl::PointXYZI>::Ptr FarRoutePlanner::BuildTerrainCloud(const perception::MapReadView& map) const {
    if (scan_feed_.HasSurroundTerrainCloud()) {
        return scan_feed_.SurroundTerrainCloud();
    }
    TerrainIngressOptions ingress;
    ingress.allow_unknown = allow_unknown_;
    ingress.vehicle_height = scheduler_.params().vehicle_height;
    return TerrainIngress::MergeClouds(TerrainIngress::GridToTerrainCloud(*map.grid, ingress),
                       scan_feed_.OverlayTerrainCloud());
}

void FarRoutePlanner::IngestPerception(const perception::MapReadView& map,
                                       const autonomy::navigation::Pose2d& robot,
                                       std::optional<double> robot_z) const {
    IngestRobot(robot, robot_z);
    if (scan_feed_.HasPendingScan()) {
        scheduler_.IngestScanCloud(scan_feed_.PendingScanCloud(), scan_feed_.ScanFrame());
    }
    if (scan_feed_.HasLocalTerrain()) {
        scheduler_.IngestLocalTerrainCloud(scan_feed_.LocalTerrainCloud(),
                                        scan_feed_.LocalTerrainFrame());
    }
    const std::string terrain_frame = scan_feed_.HasSurroundTerrainCloud()
        ? scan_feed_.SurroundTerrainFrame()
        : (map.frame_id.empty() ? WorldFrame() : map.frame_id);
    scheduler_.IngestTerrainCloud(BuildTerrainCloud(map), terrain_frame);
}

GraphUpdateStatistics FarRoutePlanner::Update(const perception::MapReadView& map) {
    autonomy::navigation::Pose2d center{map.grid ? map.grid->origin_x() + map.grid->width() * map.grid->resolution() * 0.5
                           : 0.0,
                  map.grid ? map.grid->origin_y() + map.grid->height() * map.grid->resolution() * 0.5
                           : 0.0,
                  0.0};
    return UpdateMap(map, center, std::nullopt, std::nullopt);
}

GraphUpdateStatistics FarRoutePlanner::Update(const perception::MapReadView& map,
                                         const autonomy::navigation::Pose2d& robot,
                                         std::optional<double> robot_z) {
    return UpdateMap(map, robot, robot, robot_z);
}

void FarRoutePlanner::PublishSnapshot(const perception::MapReadView& map) const {
    RuntimeGuard runtime(scheduler_);
    const std::string frame = map.frame_id.empty() ? WorldFrame() : map.frame_id;
    graph_ = std::make_shared<automsgs::msgs::geometry_msgs::Graph>(
        MakeVisibility(scheduler_.navigation_graph(), frame));
    polygons_ = std::make_shared<automsgs::msgs::visualization_msgs::PolygonArray>(MakePolygons(frame));
    graph_pub_.Publish(scheduler_.LastEncodedGraph());
    if (options_.is_pub_boundary) {
        boundary_pub_.Publish(scheduler_.LocalBoundary(), frame,
                              static_cast<float>(scheduler_.RobotPosition().z()));
    }
}

GraphUpdateStatistics FarRoutePlanner::UpdateMap(const perception::MapReadView& map,
                                           const autonomy::navigation::Pose2d& center,
                                           const std::optional<autonomy::navigation::Pose2d>& topology_robot,
                                           std::optional<double> robot_z) {
    const auto started = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (map_ && (map.map_epoch < map_->map_epoch ||
        (map.map_epoch == map_->map_epoch &&
         map.geometry_revision < map_->geometry_revision))) return {};
    ValidateView(map);
    ApplyWorldFrame(map.frame_id);
    autonomy::navigation::Pose2d update_center = center;
    std::optional<autonomy::navigation::Pose2d> update_robot = topology_robot;
    std::optional<double> update_z = robot_z;
    if (!update_robot && odometry_feed_.HasSample()) {
        const auto odom = odometry_feed_.Latest();
        update_center = RouteProtocol::PlanarPose(odom.pose().pose());
        update_robot = update_center;
        update_z = odom.pose().pose().pose().position().z();
        IngestOdomSample(odom);
        const Point3D world = scheduler_.RobotPosition();
        const Point3D heading = scheduler_.RobotHeading();
        update_center = {world.x(), world.y(),
                         autonomy::common::math::Vec2d(heading.x(), heading.y()).Angle()};
        update_robot = update_center;
    }
    if (!autonomy::navigation::IsFinite(update_center))
        throw std::invalid_argument("visibility update needs a finite robot pose");

    const bool new_epoch = !map_ || map.map_epoch != map_->map_epoch;
    const bool overlay_changed = scan_feed_.OverlayChanged();
    if (new_epoch || overlay_changed) {
        scheduler_.ResetEnvironmentAndGraph();
        observation_revision_ = 0;
        scan_center_.reset();
        scan_center_z_.reset();
        scan_feed_.AcknowledgeOverlay();
    }
    if (update_robot) {
        scan_center_ = update_robot;
        scan_center_z_ = update_z;
    }
    IngestPerception(map, scan_center_.value_or(update_center), scan_center_z_);
    const std::size_t before_nodes = graph_ ? static_cast<std::size_t>(graph_->nodes_size()) : 0;
    const std::size_t before_edges = graph_ ? CountEdges(*graph_) : 0;
    map_ = map;
    RefreshGraph();

    GraphUpdateStatistics stats;
    const std::size_t after_nodes = graph_ ? static_cast<std::size_t>(graph_->nodes_size()) : 0;
    const std::size_t after_edges = graph_ ? CountEdges(*graph_) : 0;
    stats.SetNewNodes(after_nodes > before_nodes ? after_nodes - before_nodes : 0);
    stats.SetNewEdges(after_edges > before_edges ? after_edges - before_edges : 0);
    stats.SetFullRefresh(new_epoch || overlay_changed);
    {
        RuntimeGuard runtime(scheduler_);
        std::unordered_set<std::uint64_t> contour_edges;
        for (const auto& node : scheduler_.navigation_graph()) {
            if (!node || node->is_odometry) continue;
            if (node->is_active) stats.IncrementActiveNodes();
            if (node->is_near_node) stats.IncrementNearNodes();
            if (node->is_widely_near) stats.IncrementWideNodes();
            if (node->is_covered) stats.IncrementCoveredNodes();
            if (node->is_finalized) stats.IncrementFinalizedNodes();
            if (node->is_navigation_point) stats.IncrementNewNavigationPoints();
            for (const auto& other : node->contour_connections) {
                if (!other || other->is_odometry) continue;
                const auto a = std::min(node->id, other->id);
                const auto b = std::max(node->id, other->id);
                contour_edges.insert((static_cast<std::uint64_t>(a) << 32) | b);
            }
        }
        stats.SetContourEdges(contour_edges.size());
    }
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    ++metrics_.updates;
    metrics_.last_update_ms = elapsed_ms;
    metrics_.total_update_ms += elapsed_ms;
    metrics_.nodes = after_nodes;
    metrics_.edges = after_edges;
    metrics_.covered_nodes = stats.CoveredNodes();
    return stats;
}

bool FarRoutePlanner::StartObservation(std::shared_ptr<autolink::Node> node) {
    const bool clouds_ok = scan_feed_.Start(
        node, options_.scan,
        [this](const automsgs::msgs::sensor_msgs::PointCloud2& msg, bool scan) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
            bool has_intensity = false;
            if (!CloudConvert::CloudFromMessage(msg, cloud, &has_intensity)) return;
            if (!scan && !has_intensity) {
                AWARN << "FAR terrain cloud is missing intensity; drop the sample.";
                return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            scan_feed_.FeedCloud(cloud, scan, CloudConvert::CloudFrameId(msg));
            if (scan) {
                scheduler_.IngestScanCloud(cloud, CloudConvert::CloudFrameId(msg));
            } else if (odometry_feed_.HasSample() || scan_center_) {
                if (odometry_feed_.HasSample()) IngestOdomSample(odometry_feed_.Latest());
                scheduler_.IngestTerrainCloud(cloud, CloudConvert::CloudFrameId(msg));
            }
            if (map_) RefreshGraph();
        },
        [this](const automsgs::msgs::sensor_msgs::PointCloud2& msg) {
            pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>());
            bool has_intensity = false;
            if (!CloudConvert::CloudFromMessage(msg, cloud, &has_intensity)) return;
            if (!has_intensity) {
                AWARN << "FAR local terrain cloud is missing intensity; drop the sample.";
                return;
            }
            std::lock_guard<std::mutex> lock(mutex_);
            scan_feed_.FeedLocalTerrain(cloud, CloudConvert::CloudFrameId(msg));
            scheduler_.IngestLocalTerrainCloud(cloud, CloudConvert::CloudFrameId(msg));
            if (map_) RefreshGraph();
        });
    if (!clouds_ok) return false;
    if (!odometry_feed_.Start(node, options_.scan.odom_channel,
                          [this](const automsgs::msgs::nav_msgs::Odometry& odom) {
                              std::lock_guard<std::mutex> lock(mutex_);
                              odometry_feed_.Feed(odom);
                              IngestOdomSample(odom);
                              if (scan_feed_.HasSurroundTerrainCloud()) {
                                  scheduler_.IngestTerrainCloud(
                                      scan_feed_.SurroundTerrainCloud(),
                                      scan_feed_.SurroundTerrainFrame());
                              }
                              if (map_) RefreshGraph();
                          })) {
        return false;
    }
    graph_pub_ = GraphPublisher(node, options_.robot_vgraph_channel);
    if (node && !options_.robot_vgraph_channel.empty() && !graph_pub_.HasWriter()) return false;
    if (options_.is_pub_boundary) {
        boundary_pub_ = BoundaryPublisher(node, options_.boundary_channel);
        if (node && !options_.boundary_channel.empty() && !boundary_pub_.HasWriter()) {
            return false;
        }
    }
    return command_feed_.Start(node, options_.commands, CommandHandlers{
        [this] { ResetGraph(); },
        [this](bool update_enabled) { SetStopUpdate(!update_enabled); },
        [this](bool attemptable) { SetAttemptable(attemptable); },
        [this](const automsgs::msgs::geometry_msgs::Graph& graph) {
            ImportGraph(graph);
        }});
}

void FarRoutePlanner::SetAllowUnknown(bool allow) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (allow_unknown_ == allow) return;
    allow_unknown_ = allow;
    options_.safety.allow_unknown = allow;
    ready_ = false;
}

void FarRoutePlanner::ResetGraph() {
    std::lock_guard<std::mutex> lock(mutex_);
    scheduler_.ResetEnvironmentAndGraph();
    ready_ = false;
    observation_revision_ = 0;
    if (map_) PublishSnapshot(*map_);
    ++observation_revision_;
}

void FarRoutePlanner::SetStopUpdate(bool stop) {
    std::lock_guard<std::mutex> lock(mutex_);
    scheduler_.SetStopUpdate(stop);
}

void FarRoutePlanner::SetAttemptable(bool attemptable) {
    std::lock_guard<std::mutex> lock(mutex_);
    scheduler_.SetAttemptable(attemptable);
}

void FarRoutePlanner::ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph) {
    std::lock_guard<std::mutex> lock(mutex_);
    scheduler_.ImportGraph(graph);
    ++observation_revision_;
    if (map_) PublishSnapshot(*map_);
}

void FarRoutePlanner::FeedOdom(const automsgs::msgs::nav_msgs::Odometry& odom) {
    std::lock_guard<std::mutex> lock(mutex_);
    odometry_feed_.Feed(odom);
    IngestOdomSample(odom);
    if (scan_feed_.HasSurroundTerrainCloud()) {
        scheduler_.IngestTerrainCloud(scan_feed_.SurroundTerrainCloud(),
                                   scan_feed_.SurroundTerrainFrame());
    }
    if (map_) RefreshGraph();
}

bool FarRoutePlanner::RecordTraversal(std::uint64_t map_epoch, const std::vector<autonomy::navigation::Pose2d>& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || !map_ || map_->map_epoch != map_epoch ||
        std::any_of(path.begin(), path.end(), [](const auto& pose) {
            return !autonomy::navigation::IsFinite(pose);
        })) return false;
    for (const auto& pose : path) {
        IngestRobot(pose, scan_center_z_);
        scheduler_.UpdateGraph();
    }
    ++observation_revision_;
    ready_ = scheduler_.GraphReady();
    if (map_) PublishSnapshot(*map_);
    return true;
}

automsgs::msgs::geometry_msgs::Graph FarRoutePlanner::GraphSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return graph_ ? *graph_ : automsgs::msgs::geometry_msgs::Graph{};
}

std::shared_ptr<const automsgs::msgs::geometry_msgs::Graph> FarRoutePlanner::SharedGraph() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_ ? graph_ : nullptr;
}

automsgs::msgs::visualization_msgs::PolygonArray FarRoutePlanner::PolygonSnapshot() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return polygons_ ? *polygons_ : automsgs::msgs::visualization_msgs::PolygonArray{};
}

std::shared_ptr<const automsgs::msgs::visualization_msgs::PolygonArray> FarRoutePlanner::SharedPolygons() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return ready_ ? polygons_ : nullptr;
}

std::size_t FarRoutePlanner::CountEdges(const automsgs::msgs::geometry_msgs::Graph& graph) {
    std::unordered_set<std::uint64_t> edges;
    for (const auto& node : graph.nodes()) {
        for (const auto connected_id : node.connect_nodes()) {
            const auto first_id = std::min(node.id(), connected_id);
            const auto second_id = std::max(node.id(), connected_id);
            edges.insert((static_cast<std::uint64_t>(first_id) << 32) | second_id);
        }
    }
    return edges.size();
}

std::optional<FarMapEvidence> FarRoutePlanner::Evidence() const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!ready_ || !map_ || !graph_) return {};
    return RouteProtocol::MakeGraphEvidence(*map_);
}

std::uint64_t FarRoutePlanner::ObservationRevision() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return observation_revision_;
}

PlannerMetrics FarRoutePlanner::Metrics() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return metrics_;
}

FarRoute FarRoutePlanner::CreateRoute(const autonomy::navigation::Pose2d& start, const autonomy::navigation::Pose2d& goal,
                                      const std::function<bool()>& canceled,
                                      std::optional<double> start_z,
                                      std::optional<double> goal_z) const {
    const auto started = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    FarRoute result;
    auto finish = [&] {
        ++metrics_.queries;
        metrics_.last_query_ms = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - started).count();
        metrics_.total_query_ms += metrics_.last_query_ms;
        return result;
    };
    if (canceled && canceled()) {
        result.canceled = true;
        return finish();
    }
    if (!ready_ || !map_ || !graph_ || !autonomy::navigation::IsFinite(start) ||
        !autonomy::navigation::IsFinite(goal)) {
        return finish();
    }
    result.evidence = RouteProtocol::MakeGraphEvidence(*map_);
    result.map_epoch = map_->map_epoch;
    result.geometry_revision = map_->geometry_revision;
    result.path.mutable_header()->set_frame_id(map_->frame_id);
    result.goal_pose = RouteProtocol::RoutePose(goal, map_->frame_id);
    result.observation_revision = observation_revision_;

    const bool need_refresh = [&] {
        std::lock_guard<std::mutex> cache_lock(RouteCacheMutex());
        const auto it = RouteCaches().find(this);
        if (it == RouteCaches().end() || !it->second.last_refresh_start ||
            it->second.last_refresh_rev != observation_revision_) {
            return true;
        }
        return autonomy::navigation::Distance(*it->second.last_refresh_start, start) > 1e-4;
    }();
    if (need_refresh) {
        IngestRobot(start, start_z);
        RefreshGraph();
        std::lock_guard<std::mutex> cache_lock(RouteCacheMutex());
        auto& entry = RouteCaches()[this];
        entry.last_refresh_start = start;
        entry.last_refresh_rev = observation_revision_;
    }
    result.evidence = RouteProtocol::MakeGraphEvidence(*map_);
    result.observation_revision = observation_revision_;
    scheduler_.SetGoal(Point3D(static_cast<float>(goal.x), static_cast<float>(goal.y),
                            ResolveHeight(goal_z)),
                    map_->frame_id);
    PlanOutput plan;
    const bool planned = scheduler_.Plan(plan.path, plan.reach_goal, plan.free_nav,
                                      plan.planning_fails, plan.free_goal);
    {
        RuntimeGuard runtime(scheduler_);
        plan.goal_node = scheduler_.graph_planner().goal_node();
        plan.used_momentum = scheduler_.UsedLastMomentum();
    }
    auto get_safety = [&]() -> std::shared_ptr<autonomy::navigation::GeometrySafety> {
        if (!map_ || !map_->grid) return nullptr;
        auto safety_opts = options_.safety;
        safety_opts.allow_unknown = allow_unknown_;
        return GetCachedSafety(this, map_->grid, safety_opts);
    };
    if (!planned || plan.path.size() < 2) {
        if (auto safety = get_safety()) {
            if (safety->VerifyPose(start).safe && safety->VerifyPose(goal).safe) {
                if (auto fallback = BuildSafeGridFallbackRoute(
                        *map_, *safety, start, goal, canceled, observation_revision_)) {
                    result = std::move(*fallback);
                    return finish();
                }
            }
        }
        result.attempted = plan.planning_fails;
        result.reach_goal = plan.reach_goal;
        return finish();
    }
    result = RouteEncoder::Encode(start, goal, plan, map_->frame_id);
    result.reach_goal = plan.reach_goal;
    result.map_epoch = map_->map_epoch;
    result.geometry_revision = map_->geometry_revision;
    if (auto safety = get_safety()) {
        if (safety->VerifyPose(start).safe && safety->VerifyPose(goal).safe &&
            !safety->VerifyPath(RouteProtocol::ToNavigationPath(result.path)).safe) {
            if (auto fallback = BuildSafeGridFallbackRoute(
                    *map_, *safety, start, goal, canceled, observation_revision_)) {
                result = std::move(*fallback);
                return finish();
            }
            result.success = false;
            result.path.Clear();
            return finish();
        }
    }
    if (map_) {
        ++observation_revision_;
        PublishSnapshot(*map_);
        result.evidence = RouteProtocol::MakeGraphEvidence(*map_);
        result.observation_revision = observation_revision_;
        std::lock_guard<std::mutex> cache_lock(RouteCacheMutex());
        auto& entry = RouteCaches()[this];
        entry.last_refresh_start = start;
        entry.last_refresh_rev = observation_revision_;
    }
    return finish();
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
