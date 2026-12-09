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
 * @file far_planner.cpp
 * @brief Native configuration, immutable map reads and versioned route commits.
 */
#include "autonomy/planning/planner/far_planner/far_planner.hpp"

#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "autonomy/planning/planner/far_planner/native_route_protocol.hpp"
#include "autonomy/map/costmap_2d/costmap_2d_wrapper.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {
bool PoseValid(const automsgs::msgs::geometry_msgs::PoseStamped& pose) {
    const auto& p = pose.pose().position(); const auto& q = pose.pose().orientation();
    const double norm = q.x()*q.x()+q.y()*q.y()+q.z()*q.z()+q.w()*q.w();
    return std::isfinite(p.x()) && std::isfinite(p.y()) && std::isfinite(p.z()) &&
           std::isfinite(norm) && norm > 1e-12;
}
Pose2d PlanarPose(const automsgs::msgs::geometry_msgs::PoseStamped& pose) {
    const auto& p = pose.pose().position(); const auto& q = pose.pose().orientation();
    const double norm = q.x()*q.x()+q.y()*q.y()+q.z()*q.z()+q.w()*q.w();
    return {p.x(),p.y(),std::atan2(2*(q.w()*q.z()+q.x()*q.y()),
                                  norm-2*(q.y()*q.y()+q.z()*q.z()))};
}
}  // namespace

FarPlannerSettings ReadFarPlannerSettings(const proto::FarPlannerOptions& options) {
    FarPlannerSettings settings;
    if (options.has_maximum_nodes()) settings.maximum_nodes = options.maximum_nodes();
    if (options.has_maximum_cells()) {
        if (options.maximum_cells() > std::numeric_limits<std::size_t>::max())
            throw std::length_error("FAR map capacity exceeds addressable size");
        settings.maximum_cells = static_cast<std::size_t>(options.maximum_cells());
    }
    if (!settings.maximum_nodes || !settings.maximum_cells)
        throw std::invalid_argument("FAR capacities must be positive");
    if (options.has_edge_confirmation_votes())
        settings.edge_confirmation_votes = options.edge_confirmation_votes();
    if (!settings.edge_confirmation_votes || settings.edge_confirmation_votes > 32)
        throw std::invalid_argument("FAR edge confirmation votes must be within [1, 32]");
    if (options.has_horizontal_margin()) settings.safety.horizontal_margin = options.horizontal_margin();
    if (options.has_robot_height()) settings.safety.robot_height = options.robot_height();
    if (options.has_vertical_margin()) settings.safety.vertical_margin = options.vertical_margin();
    if (options.has_max_floor_step()) settings.safety.max_floor_step = options.max_floor_step();
    if (options.has_costmap_footprint_inflated())
        settings.costmap_footprint_inflated = options.costmap_footprint_inflated();
    if (options.has_goal_adjust_radius()) {
        if (options.goal_adjust_radius() < 0 || !std::isfinite(options.goal_adjust_radius()))
            throw std::invalid_argument("FAR goal adjust radius must be finite and non-negative");
        settings.goal_adjust_radius = options.goal_adjust_radius();
    }
    if (options.has_momentum_distance()) {
        if (options.momentum_distance() < 0 || !std::isfinite(options.momentum_distance()))
            throw std::invalid_argument("FAR momentum distance must be finite and non-negative");
        settings.momentum_distance = options.momentum_distance();
    }
    if (options.has_momentum_threshold())
        settings.momentum_threshold = options.momentum_threshold();
    if (options.has_edge_deletion_votes()) {
        settings.edge_deletion_votes = options.edge_deletion_votes();
    }
    if (!settings.edge_deletion_votes || settings.edge_deletion_votes > 32)
        throw std::invalid_argument("FAR edge deletion votes must be within [1, 32]");
    if (options.has_terrain_corridor_radius()) {
        if (!std::isfinite(options.terrain_corridor_radius()) ||
            options.terrain_corridor_radius() < 0)
            throw std::invalid_argument("FAR terrain corridor radius must be finite and non-negative");
        settings.terrain_corridor_radius = options.terrain_corridor_radius();
    }
    if (options.has_dynamic_near_distance()) {
        if (!std::isfinite(options.dynamic_near_distance()) ||
            options.dynamic_near_distance() <= 0)
            throw std::invalid_argument("FAR dynamic near distance must be finite and positive");
        settings.dynamic_near_distance = options.dynamic_near_distance();
    }
    if (options.has_dynamic_wide_distance()) {
        if (!std::isfinite(options.dynamic_wide_distance()) ||
            options.dynamic_wide_distance() < settings.dynamic_near_distance)
            throw std::invalid_argument("FAR dynamic wide distance must be at least the near distance");
        settings.dynamic_wide_distance = options.dynamic_wide_distance();
    }
    if (options.has_topology_filter()) settings.topology_filter = options.topology_filter();
    if (options.has_allow_unknown())
        settings.safety.allow_unknown = options.allow_unknown();
    if (options.has_use_image_contours())
        settings.use_image_contours = options.use_image_contours();
    if (options.has_terrain_cloud_channel())
        settings.terrain_cloud_channel = options.terrain_cloud_channel();
    if (options.has_scan_cloud_channel())
        settings.scan_cloud_channel = options.scan_cloud_channel();
    if (options.has_rgbd_cloud_channel())
        settings.rgbd_cloud_channel = options.rgbd_cloud_channel();
    if (options.has_sensor_range()) {
        if (!std::isfinite(options.sensor_range()) || options.sensor_range() <= 0)
            throw std::invalid_argument("FAR sensor range must be finite and positive");
        settings.sensor_range = options.sensor_range();
    }
    if (options.has_ceil_height()) {
        if (!std::isfinite(options.ceil_height()) || options.ceil_height() <= 0)
            throw std::invalid_argument("FAR ceil height must be finite and positive");
        settings.ceil_height = options.ceil_height();
    }
    if (options.has_maximum_connections()) {
        if (options.maximum_connections() > std::numeric_limits<std::size_t>::max())
            throw std::length_error("FAR fanout exceeds addressable size");
        settings.maximum_connections = options.maximum_connections();
    }
    auto validation_map = std::make_shared<autonomy::navigation::GridMap>(1, 1, 1.0);
    autonomy::navigation::GeometrySafety validation(validation_map, settings.safety);
    return settings;
}

FarPlanner::FarPlanner(const proto::PlannerOptions& options, const std::string& name,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap)
    : FarPlanner(options, name, std::move(costmap), ReadFarPlannerSettings(options.far_planner())) {}

FarPlanner::FarPlanner(const proto::PlannerOptions& options, const std::string& name,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap, FarPlannerSettings settings)
    : GlobalPlanner(options,name,std::move(costmap)) {
    if (!costmap_) throw std::invalid_argument("FarPlanner needs a native Costmap");
    if (costmap_->getUseRadius()) settings.safety.robot_radius = costmap_->getRobotRadius();
    else {
        double radius = 0;
        for (const auto& p : costmap_->getRobotFootprint())
            radius = std::max(radius,std::hypot(p.x(),p.y()));
        if (radius > 0) settings.safety.robot_radius = radius;
    }
    Initialize(settings);
}

void FarPlanner::Initialize(FarPlannerSettings settings) {
    if (route_planner_) throw std::logic_error("FarPlanner already configured");

    /*
     * Validate the actual safety values, independently from a preinflated map.
     */
    auto validation_map = std::make_shared<autonomy::navigation::GridMap>(1,1,1.0);
    autonomy::navigation::GeometrySafety check(validation_map,settings.safety);
    DynamicGraphOptions dynamic;
    dynamic.votes_size = std::max<unsigned>(10, settings.edge_deletion_votes);
    dynamic.deletion_votes = settings.edge_deletion_votes;
    dynamic.near_distance = settings.dynamic_near_distance;
    dynamic.wide_distance = settings.dynamic_wide_distance;
    TerrainPlannerOptions terrain;
    terrain.enabled = settings.terrain_corridor_radius > 0;
    terrain.corridor_radius = settings.terrain_corridor_radius;
    FarRoutePlannerOptions route_options;
    route_options.safety = settings.safety;
    route_options.maximum_nodes = settings.maximum_nodes;
    route_options.edge_confirmation_votes = settings.edge_confirmation_votes;
    route_options.goal_adjust_radius = settings.goal_adjust_radius;
    route_options.momentum_distance = settings.momentum_distance;
    route_options.momentum_threshold = settings.momentum_threshold;
    route_options.dynamic = dynamic;
    route_options.terrain = terrain;
    route_options.maximum_connections = settings.maximum_connections;
    route_options.topology_filter = settings.topology_filter;
    route_options.use_image_contours = settings.use_image_contours;
    route_options.scan.terrain_range = settings.sensor_range;
    route_options.scan.ceil_height = settings.ceil_height;
    route_options.scan.terrain_channel = settings.terrain_cloud_channel;
    route_options.scan.scan_channel = settings.scan_cloud_channel;
    route_options.scan.rgbd_channel = settings.rgbd_cloud_channel;
    auto routes = std::make_shared<FarRoutePlanner>(route_options);
    auto reader = std::make_shared<MapHandler>(settings.maximum_cells);
    settings_ = settings; route_planner_ = std::move(routes); costmap_reader_ = std::move(reader);
    ++configuration_version_;
}

void FarPlanner::Configure(const proto::PlannerOptions& options, const std::string& name,
                             MapViewSource source, FarPlannerSettings settings) {
    if (!source || name.empty()) throw std::invalid_argument("invalid FarPlanner configuration");
    std::lock_guard<std::mutex> lock(mutex_);

    /*
     * Configure() is the path used by the planner server, and it used to skip
     * the footprint-derived radius applied by the constructor.  The route model
     * then required 0.20 m while exploration certified goals at 0.105 m, so a
     * robot standing 0.11 m from a wall could never obtain a route.  Adopt the
     * same body radius here so both layers agree on one footprint.
     */
    if (costmap_) {
        if (costmap_->getUseRadius()) settings.safety.robot_radius = costmap_->getRobotRadius();
        else {
            double radius = 0;
            for (const auto& p : costmap_->getRobotFootprint())
                radius = std::max(radius, std::hypot(p.x(), p.y()));
            if (radius > 0) settings.safety.robot_radius = radius;
        }
    }
    AINFO << "FAR_ROUTE_LIMITS robot_radius=" << settings.safety.robot_radius
          << " horizontal_margin=" << settings.safety.horizontal_margin
          << " required=" << settings.safety.robot_radius + settings.safety.horizontal_margin;
    Initialize(settings); options_ = options; name_ = name; map_source_ = std::move(source);
}
void FarPlanner::SetMapViewSource(MapViewSource source) {
    if (!source) throw std::invalid_argument("FAR map source is empty");
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) throw std::logic_error("FarPlanner is not configured");
    map_source_ = std::move(source);
    ++configuration_version_;
}
void FarPlanner::SetCostmapReadMetadata(CostmapReadMetadata metadata) {
    if (!metadata.alignment_id || !std::isfinite(metadata.observation_source_stamp) ||
        metadata.observation_source_stamp < 0)
        throw std::invalid_argument("invalid FAR Costmap metadata");
    std::lock_guard<std::mutex> lock(mutex_); metadata_ = metadata; ++configuration_version_;
}
bool FarPlanner::StartObservation(autolink::Node* node) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) {
        throw std::logic_error("FarPlanner is not configured");
    }
    return route_planner_->StartObservation(node);
}

std::shared_ptr<FarRoutePlanner> FarPlanner::SharedRoutePlanner() const {
    std::lock_guard<std::mutex> lock(mutex_); return route_planner_;
}
std::optional<perception::MapReadView> FarPlanner::LatestMapView() const {
    std::lock_guard<std::mutex> lock(mutex_); return latest_map_;
}
std::optional<FarRoute> FarPlanner::LastRoute() const {
    std::lock_guard<std::mutex> lock(mutex_); return last_route_;
}

uint32 FarPlanner::QueryRoute(const automsgs::msgs::geometry_msgs::PoseStamped& start,
    const automsgs::msgs::geometry_msgs::PoseStamped& goal, FarRoute& route,
    bool evidence_only, std::function<bool()> cancel_checker) {
    route = {};
    MapViewSource source;
    std::shared_ptr<FarRoutePlanner> routes;
    std::shared_ptr<MapHandler> reader;
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap;
    FarPlannerSettings settings;
    CostmapReadMetadata metadata;
    std::uint64_t configuration;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        configuration = configuration_version_;
        source = map_source_; routes = route_planner_; reader = costmap_reader_;
        costmap = costmap_; settings = settings_; metadata = metadata_;
    }
    auto canceled = [&] { return cancel_checker && cancel_checker(); };
    try {
        if (canceled()) return proto::PLANNER_CANCELED;
        if (!routes) return proto::PLANNER_NOT_INITIALIZED;
        if (!evidence_only && !PoseValid(start)) return proto::PLANNER_INVALID_START;
        if (!evidence_only && !PoseValid(goal)) return proto::PLANNER_INVALID_GOAL;
        std::optional<perception::MapReadView> view;
        if (source) view = source();
        else if (costmap && costmap->getCostmap())
            view = reader->Read(*costmap->getCostmap(), costmap->getGlobalFrameID(),
                                metadata, settings.costmap_footprint_inflated);
        if (canceled()) return proto::PLANNER_CANCELED;
        if (!view || !view->grid || !view->map_epoch || !view->geometry_revision)
            return proto::PLANNER_NOT_INITIALIZED;
        if (view->frame_id != view->grid->frame_id() || (!evidence_only &&
            (start.header().frame_id() != view->frame_id || goal.header().frame_id() != view->frame_id)))
            return proto::PLANNER_TF_ERROR;
        if (evidence_only) {
            routes->Update(*view);
        } else {
            /*
             * FAR TopoFilterContours needs the robot inside its contour set.
             */
            routes->Update(*view, PlanarPose(start));
        }
        const auto evidence = routes->Evidence();
        if (!evidence || evidence->map_epoch != view->map_epoch ||
            evidence->geometry_revision != view->geometry_revision)
            return proto::PLANNER_TF_ERROR;
        if (!(evidence->observation_cut == view->observation_cut) ||
            !(evidence->observation_baseline == view->observation_baseline) ||
            evidence->observation_recovery_generation != view->observation_recovery_generation)
            return proto::PLANNER_CANCELED;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (configuration != configuration_version_) return proto::PLANNER_CANCELED;
            latest_map_ = *view;
        }
        route.evidence = evidence;
        route.map_epoch = evidence->map_epoch;
        route.geometry_revision = evidence->geometry_revision;
        route.path.frame_id = evidence->frame_id;
        if (evidence_only) {
            /*
             * A provenance refresh never manufactures a successful route.
             */
        } else {
            const Pose2d from = PlanarPose(start), to = PlanarPose(goal);
            if (!view->grid->WorldToCell(from)) return proto::PLANNER_INVALID_START;
            if (!view->grid->WorldToCell(to)) return proto::PLANNER_INVALID_GOAL;
            EdgeValidator validator(*view, settings.safety);
            /*
             * CreateRoute already reprojects an in-collision start (FindStartAnchor)
             * the same way blocked goals are adjusted. Rejecting StartEscapable here
             * skipped that and left AutoSim GT poses (body on lethal cells) as
             * PLANNER_BLOCKED_START with route=0 even when the graph had a path.
             */
            route = routes->CreateRoute(from, to, canceled);
            if (route.canceled || canceled()) return proto::PLANNER_CANCELED;
            if (!route.success) {
                if (!validator.StartEscapable(from)) return proto::PLANNER_BLOCKED_START;
                if (!validator.PoseSafe(to)) return proto::PLANNER_BLOCKED_GOAL;
                return proto::PLANNER_NO_PATH_FOUND;
            }
            if (route.path.poses.empty()) return proto::PLANNER_EMPTY_PATH;
        }
        if (canceled()) { route = {}; route.canceled = true; return proto::PLANNER_CANCELED; }
        const auto current = routes->Evidence();
        if (!current || !route.evidence || current->map_epoch != route.map_epoch ||
            current->geometry_revision != route.geometry_revision ||
            current->observation_revision != route.evidence->observation_revision ||
            !(current->observation_cut == route.evidence->observation_cut) ||
            !(current->observation_baseline == route.evidence->observation_baseline) ||
            current->observation_recovery_generation != route.evidence->observation_recovery_generation) {
            route = {}; return proto::PLANNER_CANCELED;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (configuration != configuration_version_) { route = {}; return proto::PLANNER_CANCELED; }
        return proto::PLANNER_SUCCESS;
    } catch (...) {
        route = {}; return proto::PLANNER_INTERNAL_ERROR;
    }
}

uint32 FarPlanner::CreatePlan(const automsgs::msgs::geometry_msgs::PoseStamped& start,
    const automsgs::msgs::geometry_msgs::PoseStamped& goal,
    automsgs::msgs::nav_msgs::Path& plan, std::function<bool()> cancel_checker) {
    plan.Clear();
    std::uint64_t request, configuration;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        request = ++latest_request_; configuration = configuration_version_;
        last_route_.reset();
    }
    auto canceled = [&] { return cancel_checker && cancel_checker(); };
    try {
        FarRoute route;
        const auto code = QueryRoute(start, goal, route, false, cancel_checker);
        if (code != proto::PLANNER_SUCCESS) return code;
        auto candidate = EncodeRoutePath(route, start, goal);
        if (canceled()) return proto::PLANNER_CANCELED;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (request != latest_request_ || configuration != configuration_version_)
                return proto::PLANNER_CANCELED;
            const auto current = route_planner_->Evidence();
            if (!current || !route.evidence || route.map_epoch != current->map_epoch ||
                route.geometry_revision != current->geometry_revision ||
                current->observation_revision != route.evidence->observation_revision ||
                !(route.evidence->observation_cut == current->observation_cut) ||
                !(route.evidence->observation_baseline == current->observation_baseline) ||
                route.evidence->observation_recovery_generation != current->observation_recovery_generation)
                return proto::PLANNER_CANCELED;
            last_route_ = std::move(route); plan.Swap(&candidate);
        }
        return proto::PLANNER_SUCCESS;
    } catch (...) {
        plan.Clear();
        std::lock_guard<std::mutex> lock(mutex_);
        if (request == latest_request_) last_route_.reset();
        return proto::PLANNER_INTERNAL_ERROR;
    }
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

using autonomy::planning::planner::far_planner::FarPlanner;
using autonomy::planning::common::GlobalPlanner;
AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(FarPlanner, GlobalPlanner);
