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
 * @file planner.cpp
 * @brief Native configuration, immutable map reads and versioned route commits.
 */
#include "autonomy/planning/planner/far_planner/planner.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <utility>
#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "autonomy/common/math/vec2d.hpp"
#include "autonomy/planning/planner/far_planner/route_protocol.hpp"
#include "autonomy/map/costmap_2d/costmap_2d_wrapper.hpp"
#include "autonomy/transform/buffer.hpp"
#include "autonomy/transform/tf2/exceptions.h"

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
bool TransformPoseToFrame(automsgs::msgs::geometry_msgs::PoseStamped& pose,
                          const std::string& frame) {
    if (pose.header().frame_id().empty() || pose.header().frame_id() == frame) {
        pose.mutable_header()->set_frame_id(frame);
        return true;
    }
    auto* tf_buffer = autonomy::transform::Buffer::Instance();
    if (!tf_buffer) return false;
    try {
        pose = tf_buffer->transform(pose, frame, 1.0f);
        return true;
    } catch (const autonomy::transform::tf2::TransformException&) {
        return false;
    } catch (const std::exception&) {
        return false;
    }
}
autonomy::navigation::Pose2d PlanarPose(const automsgs::msgs::geometry_msgs::PoseStamped& pose) {
    return RouteProtocol::PlanarPose(pose);
}
}  // namespace

FarPlanner::FarPlanner(const proto::PlannerOptions& options, const std::string& name,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap)
    : FarPlanner(options, name, std::move(costmap), ReadPlannerSettings(options.far_planner())) {}

FarPlanner::FarPlanner(const proto::PlannerOptions& options, const std::string& name,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap, PlannerSettings settings)
    : GlobalPlanner(options,name,std::move(costmap)) {
    if (!costmap_) throw std::invalid_argument("FarPlanner needs a native Costmap");
    if (costmap_->getUseRadius()) settings.safety.robot_radius = costmap_->getRobotRadius();
    else {
        double radius = 0;
        for (const auto& p : costmap_->getRobotFootprint())
            radius = std::max(radius, autonomy::common::math::Vec2d(p.x(), p.y()).Length());
        if (radius > 0) settings.safety.robot_radius = radius;
    }
    if (settings.world_frame.empty()) settings.world_frame = costmap_->getGlobalFrameID();
    Initialize(settings);
}

void FarPlanner::Initialize(PlannerSettings settings) {
    if (route_planner_) throw std::logic_error("FarPlanner already configured");
    if (settings.world_frame.empty() && costmap_) {
        settings.world_frame = costmap_->getGlobalFrameID();
    }

    /*
     * Validate the actual safety values, independently from a preinflated map.
     */
    auto validation_map = std::make_shared<autonomy::navigation::GridMap>(1,1,1.0);
    autonomy::navigation::GeometrySafety check(validation_map,settings.safety);
    auto routes = std::make_shared<FarRoutePlanner>(MakeRouteOptions(settings));
    auto reader = std::make_shared<CostmapReader>(settings.maximum_cells);
    settings_ = settings; route_planner_ = std::move(routes); costmap_reader_ = std::move(reader);
    ++configuration_version_;
}

void FarPlanner::Configure(const proto::PlannerOptions& options, const std::string& name,
                             MapViewSource source, PlannerSettings settings) {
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
                radius = std::max(radius, autonomy::common::math::Vec2d(p.x(), p.y()).Length());
            if (radius > 0) settings.safety.robot_radius = radius;
        }
        if (settings.world_frame.empty()) settings.world_frame = costmap_->getGlobalFrameID();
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
bool FarPlanner::StartObservation(std::shared_ptr<autolink::Node> node) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) {
        throw std::logic_error("FarPlanner is not configured");
    }
    return route_planner_->StartObservation(node);
}
void FarPlanner::ResetGraph() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) throw std::logic_error("FarPlanner is not configured");
    route_planner_->ResetGraph();
}
void FarPlanner::SetStopUpdate(bool stop) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) throw std::logic_error("FarPlanner is not configured");
    route_planner_->SetStopUpdate(stop);
}
void FarPlanner::SetAttemptable(bool attemptable) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) throw std::logic_error("FarPlanner is not configured");
    route_planner_->SetAttemptable(attemptable);
}
void FarPlanner::ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!route_planner_) throw std::logic_error("FarPlanner is not configured");
    route_planner_->ImportGraph(graph);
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
    std::shared_ptr<CostmapReader> reader;
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap;
    PlannerSettings settings;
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
        auto start_world = start;
        auto goal_world = goal;
        if (!evidence_only && !PoseValid(start_world)) return proto::PLANNER_INVALID_START;
        if (!evidence_only && !PoseValid(goal_world)) return proto::PLANNER_INVALID_GOAL;
        std::optional<perception::MapReadView> view;
        if (source) view = source();
        else if (costmap && costmap->getCostmap())
            view = reader->Read(*costmap->getCostmap(), costmap->getGlobalFrameID(),
                                metadata, settings.costmap_footprint_inflated);
        if (canceled()) return proto::PLANNER_CANCELED;
        if (!view || !view->grid || !view->map_epoch || !view->geometry_revision)
            return proto::PLANNER_NOT_INITIALIZED;
        if (view->frame_id != view->grid->frame_id())
            return proto::PLANNER_TF_ERROR;
        if (!evidence_only &&
            (!TransformPoseToFrame(start_world, view->frame_id) ||
             !TransformPoseToFrame(goal_world, view->frame_id)))
            return proto::PLANNER_TF_ERROR;
        if (evidence_only) {
            routes->Update(*view);
        } else {
            routes->Update(*view, PlanarPose(start_world), start_world.pose().position().z());
        }
        const auto evidence = routes->Evidence();
        if (!evidence || evidence->map_epoch() != view->map_epoch ||
            evidence->geometry_revision() != view->geometry_revision)
            return proto::PLANNER_CANCELED;
        if (!RouteProtocol::EvidenceMatchesMap(*evidence, *view))
            return proto::PLANNER_CANCELED;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (configuration != configuration_version_) return proto::PLANNER_CANCELED;
            latest_map_ = *view;
        }
        route.evidence = evidence;
        route.map_epoch = evidence->map_epoch();
        route.geometry_revision = evidence->geometry_revision();
        route.path.mutable_header()->set_frame_id(evidence->frame_id());
        route.observation_revision = routes->ObservationRevision();
        if (evidence_only) {
            /*
             * A provenance refresh never manufactures a successful route.
             */
        } else {
            const autonomy::navigation::Pose2d from = PlanarPose(start_world), to = PlanarPose(goal_world);
            if (!view->grid->WorldToCell(from)) return proto::PLANNER_INVALID_START;
            if (!view->grid->WorldToCell(to)) return proto::PLANNER_INVALID_GOAL;
            route = routes->CreateRoute(from, to, canceled,
                                        start_world.pose().position().z(),
                                        goal_world.pose().position().z());
            if (route.canceled || canceled()) return proto::PLANNER_CANCELED;
            if (!route.success) {
                const auto start_cell = view->grid->WorldToCell(from);
                const auto goal_cell = view->grid->WorldToCell(to);
                if (start_cell && view->grid->At(start_cell->x, start_cell->y).state ==
                    autonomy::navigation::CellState::kOccupied)
                    return proto::PLANNER_BLOCKED_START;
                if (goal_cell && view->grid->At(goal_cell->x, goal_cell->y).state ==
                    autonomy::navigation::CellState::kOccupied && !route.goal_adjusted)
                    return proto::PLANNER_BLOCKED_GOAL;
                return proto::PLANNER_NO_PATH_FOUND;
            }
            if (route.path.poses_size() == 0) return proto::PLANNER_EMPTY_PATH;
        }
        if (canceled()) { route = {}; route.canceled = true; return proto::PLANNER_CANCELED; }
        const auto current = routes->Evidence();
        if (!current || !route.evidence || current->map_epoch() != route.map_epoch ||
            current->geometry_revision() != route.geometry_revision ||
            routes->ObservationRevision() != route.observation_revision ||
            current->observation_cut().SerializeAsString() !=
                route.evidence->observation_cut().SerializeAsString() ||
            current->observation_baseline().SerializeAsString() !=
                route.evidence->observation_baseline().SerializeAsString() ||
            current->observation_recovery_generation() !=
                route.evidence->observation_recovery_generation()) {
            route = {}; return proto::PLANNER_CANCELED;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        if (configuration != configuration_version_) { route = {}; return proto::PLANNER_CANCELED; }
        return proto::PLANNER_SUCCESS;
    } catch (const std::exception& error) {
        AERROR << "FAR QueryRoute failed: " << error.what();
        route = {};
        return proto::PLANNER_INTERNAL_ERROR;
    } catch (...) {
        AERROR << "FAR QueryRoute failed with an unknown exception.";
        route = {};
        return proto::PLANNER_INTERNAL_ERROR;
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
        auto candidate = RouteProtocol::EncodeRoutePath(route, start, goal);
        if (canceled()) return proto::PLANNER_CANCELED;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (request != latest_request_ || configuration != configuration_version_)
                return proto::PLANNER_CANCELED;
            const auto current = route_planner_->Evidence();
            if (!current || !route.evidence || route.map_epoch != current->map_epoch() ||
                route.geometry_revision != current->geometry_revision() ||
                route_planner_->ObservationRevision() != route.observation_revision ||
                route.evidence->observation_cut().SerializeAsString() !=
                    current->observation_cut().SerializeAsString() ||
                route.evidence->observation_baseline().SerializeAsString() !=
                    current->observation_baseline().SerializeAsString() ||
                route.evidence->observation_recovery_generation() !=
                    current->observation_recovery_generation())
                return proto::PLANNER_CANCELED;
            last_route_ = std::move(route); plan.Swap(&candidate);
        }
        return proto::PLANNER_SUCCESS;
    } catch (const std::exception& error) {
        AERROR << "FAR CreatePlan failed: " << error.what();
        plan.Clear();
        std::lock_guard<std::mutex> lock(mutex_);
        if (request == latest_request_) last_route_.reset();
        return proto::PLANNER_INTERNAL_ERROR;
    } catch (...) {
        AERROR << "FAR CreatePlan failed with an unknown exception.";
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
