/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include "autonomy/planning/planner_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <thread>
#include <unordered_map>
#include <utility>
#include <vector>

#include <automsgs/msgs/builtin_interfaces/duration.pb.h>
#include <automsgs/msgs/builtin_interfaces/time.pb.h>
#include <automsgs/msgs/geometry_msgs/point.pb.h>
#include <automsgs/msgs/geometry_msgs/pose.pb.h>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/quaternion.pb.h>
#include <automsgs/msgs/geometry_msgs/transform.pb.h>
#include <automsgs/msgs/geometry_msgs/transform_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/twist.pb.h>
#include <automsgs/msgs/geometry_msgs/twist_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/vector3.pb.h>
#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/msgs/time_utils.hpp>
#include "autolink/node/node.hpp"
#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"
#include "autonomy/common/nav_log.hpp"
#include "autonomy/common/time.hpp"
#include "autonomy/map/costmap_2d/cost_values.hpp"
#include "autonomy/map/costmap_2d/costmap_2d.hpp"
#include "autonomy/planning/common/planner_exceptions.hpp"
#include "autonomy/planning/common/smoother_exceptions.hpp"
#include "autonomy/planning/constants.hpp"
#include "autonomy/planning/planner/dijkstra/dijkstra_planner.hpp"
#include "autonomy/planning/planner/navfn/navfn_planner.hpp"
#include "autonomy/planning/planner/tare_planner/tare_planner.hpp"
#include "autonomy/planning/planner/theta_star/theta_star_planner.hpp"
#include "autonomy/planning/planner/far_planner/visualizer/planner_visualizer.hpp"
#include "autonomy/planning/planner/far_planner/planner.hpp"
#include "autonomy/planning/utils/geometry_utils.hpp"
#include "autonomy/planning/utils/simple_smoother.hpp"
#include "autonomy/transform/tf2/utils.h"

namespace autonomy {
namespace planning {

using Time = automsgs::msgs::builtin_interfaces::Time;

namespace {

using PluginPm = autolink::plugin_manager::PluginManager;

struct PluginSpec {
    std::string id;
    std::string type;
};

const std::unordered_map<std::string, std::string>& PlannerClassAliases() {
    static const std::unordered_map<std::string, std::string> kAliases = {
        {"navfn_planner", "NavfnPlanner"},
        {"dijkstra_planner", "DijkstraPlanner"},
        {"theta_star_planner", "ThetaStarPlanner"},
        {"tare_planner", "TarePlanner"},
        {"tare_explorer", "TarePlanner"},
        {"TareExplorerPlanner", "TarePlanner"},
        {"far_planner", "FarPlanner"},
        {"vista_planner", "FarPlanner"},
        {"VistaPlanner", "FarPlanner"},
    };
    return kAliases;
}

std::string ResolvePlannerClass(const std::string& plugin_id) {
    const auto& aliases = PlannerClassAliases();
    const auto it = aliases.find(plugin_id);
    return it != aliases.end() ? it->second : plugin_id;
}

std::vector<PluginSpec> ParsePluginSpecs(
    const std::vector<std::string>& entries) {
    std::vector<PluginSpec> specs;
    specs.reserve(entries.size());
    for (const auto& entry_str : entries) {
        if (entry_str.empty()) {
            continue;
        }
        PluginSpec spec;
        const size_t colon = entry_str.find(':');
        if (colon != std::string::npos) {
            spec.id = entry_str.substr(0, colon);
            spec.type = entry_str.substr(colon + 1);
        } else {
            spec.id = entry_str;
            spec.type = ResolvePlannerClass(entry_str);
        }
        if (!spec.id.empty() && !spec.type.empty()) {
            specs.push_back(std::move(spec));
        }
    }
    return specs;
}

void LoadExternalPlugins(const proto::PlannerOptions& options) {
    static bool loaded = false;
    if (loaded) {
        return;
    }
    auto* pm = PluginPm::Instance();
    pm->RegisterInProcessClass<common::GlobalPlanner>("NavfnPlanner");
    pm->RegisterInProcessClass<common::GlobalPlanner>("DijkstraPlanner");
    pm->RegisterInProcessClass<common::GlobalPlanner>("ThetaStarPlanner");
    pm->RegisterInProcessClass<common::GlobalPlanner>("TarePlanner");
    pm->RegisterInProcessClass<common::GlobalPlanner>("FarPlanner");
    for (const auto& path : options.planner_plugin_libraries()) {
        if (path.empty()) {
            continue;
        }
        if (!pm->LoadPlugin(path)) {
            AWARN << "Failed to load plugin description: " << path;
        }
    }
    pm->LoadInstalledPlugins();
    loaded = true;
}

bool IsPlannerClassRegistered(const std::string& type) {
    const std::string resolved = ResolvePlannerClass(type);
    const auto names =
        PluginPm::Instance()
            ->GetDerivedClassNameByBaseClass<common::GlobalPlanner>();
    return std::find(names.begin(), names.end(), resolved) != names.end();
}

common::GlobalPlanner::SharedPtr CreatePlannerInstance(
    const std::string& type, const proto::PlannerOptions& options,
    const std::string& id,
    const std::shared_ptr<map::costmap_2d::Costmap2DWrapper>& costmap,
    const std::shared_ptr<planner::far_planner::FarPlanner>& shared_far) {
    const std::string resolved = ResolvePlannerClass(type);
    if (resolved == "NavfnPlanner") {
        return std::make_shared<planner::navfn::NavfnPlanner>(options, id,
                                                              costmap);
    }
    if (resolved == "DijkstraPlanner") {
        return std::make_shared<planner::dijkstra::DijkstraPlanner>(options, id,
                                                                    costmap);
    }
    if (resolved == "ThetaStarPlanner") {
        return std::make_shared<planner::theta_star::ThetaStarPlanner>(
            options, id, costmap);
    }
    if (resolved == "TarePlanner") {
        return std::make_shared<planner::tare_planner::TarePlanner>(
            options, id, costmap, shared_far);
    }
    if (resolved == "FarPlanner") {
        return shared_far;
    }
    auto instance =
        PluginPm::Instance()->CreateInstance<common::GlobalPlanner>(resolved);
    if (!instance) {
        return nullptr;
    }
    AWARN << "Planner plugin " << resolved
          << " created via plugin manager without constructor options; "
             "ensure it self-configures.";
    return common::GlobalPlanner::SharedPtr(std::move(instance));
}

std::shared_ptr<planner::far_planner::FarPlanner> ResolveFarOwner(
    const common::GlobalPlanner::SharedPtr& instance) {
    if (auto vista =
            std::dynamic_pointer_cast<planner::far_planner::FarPlanner>(instance)) {
        return vista;
    }
    if (const auto tare = std::dynamic_pointer_cast<
            planner::tare_planner::TarePlanner>(instance)) {
        return tare->SharedFarPlanner();
    }
    return {};
}

void NormalizePoseFrame(automsgs::msgs::geometry_msgs::PoseStamped& pose,
                        const std::string& global_frame) {
    if (pose.header().frame_id().empty()) {
        AWARN << "Pose has empty frame_id; assuming costmap global frame '"
              << global_frame << "'";
        pose.mutable_header()->set_frame_id(global_frame);
    }
}

// Spiral-search a free cell (cost < inscribed) around an occupied start so
// NavFn is not asked to propagate from a 1-cell hole inside a wall.
bool FindNearestFreeCell(map::costmap_2d::Costmap2D* grid, unsigned int mx,
                         unsigned int my, unsigned int max_r, unsigned int* ox,
                         unsigned int* oy) {
    const int size_x = static_cast<int>(grid->getSizeInCellsX());
    const int size_y = static_cast<int>(grid->getSizeInCellsY());
    auto is_free = [&](int x, int y) {
        if (x < 0 || y < 0 || x >= size_x || y >= size_y) {
            return false;
        }
        return grid->getCost(static_cast<unsigned int>(x),
                             static_cast<unsigned int>(y)) <
               map::costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    };
    if (is_free(static_cast<int>(mx), static_cast<int>(my))) {
        *ox = mx;
        *oy = my;
        return true;
    }
    for (unsigned int r = 1; r <= max_r; ++r) {
        const int ir = static_cast<int>(r);
        for (int dx = -ir; dx <= ir; ++dx) {
            const int x = static_cast<int>(mx) + dx;
            if (is_free(x, static_cast<int>(my) - ir)) {
                *ox = static_cast<unsigned int>(x);
                *oy = static_cast<unsigned int>(static_cast<int>(my) - ir);
                return true;
            }
            if (is_free(x, static_cast<int>(my) + ir)) {
                *ox = static_cast<unsigned int>(x);
                *oy = static_cast<unsigned int>(static_cast<int>(my) + ir);
                return true;
            }
        }
        for (int dy = -ir + 1; dy <= ir - 1; ++dy) {
            const int y = static_cast<int>(my) + dy;
            if (is_free(static_cast<int>(mx) - ir, y)) {
                *ox = static_cast<unsigned int>(static_cast<int>(mx) - ir);
                *oy = static_cast<unsigned int>(y);
                return true;
            }
            if (is_free(static_cast<int>(mx) + ir, y)) {
                *ox = static_cast<unsigned int>(static_cast<int>(mx) + ir);
                *oy = static_cast<unsigned int>(y);
                return true;
            }
        }
    }
    return false;
}

// Lethal start with no nearby free cell cannot be planned. Inscribed start is
// projected onto free space when possible so the path begins outside the wall.
void MaybeSnapOccupiedStart(map::costmap_2d::Costmap2D* grid,
                            automsgs::msgs::geometry_msgs::PoseStamped& start) {
    if (grid == nullptr) {
        return;
    }
    unsigned int mx = 0;
    unsigned int my = 0;
    if (!grid->worldToMap(start.pose().position().x(),
                          start.pose().position().y(), mx, my)) {
        return;
    }
    const unsigned int cost = grid->getCost(mx, my);
    if (cost < map::costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
        return;
    }
    const double res = grid->getResolution();
    const unsigned int max_r = static_cast<unsigned int>(
        std::max(1.0, std::ceil(1.5 / std::max(res, 0.01))));
    unsigned int ox = mx;
    unsigned int oy = my;
    if (FindNearestFreeCell(grid, mx, my, max_r, &ox, &oy)) {
        double wx = 0.0;
        double wy = 0.0;
        grid->mapToWorld(ox, oy, wx, wy);
        AINFO << "nav plan snap_start from="
              << ::autonomy::common::NavXY{start.pose().position().x(),
                                           start.pose().position().y()}
              << " free=" << ::autonomy::common::NavXY{wx, wy}
              << " cost=" << cost;
        start.mutable_pose()->mutable_position()->set_x(wx);
        start.mutable_pose()->mutable_position()->set_y(wy);
        return;
    }
    if (cost >= map::costmap_2d::LETHAL_OBSTACLE) {
        AWARN << "nav plan start_occupied xy="
              << ::autonomy::common::NavXY{start.pose().position().x(),
                                           start.pose().position().y()}
              << " cost=" << cost;
        throw common::StartOccupied("Start is occupied");
    }
}

void ThrowOnPlannerResultCode(uint32_t return_code,
                              const std::string& planner_id) {
    using proto::PlannerResultCode;
    switch (return_code) {
        case PlannerResultCode::PLANNER_SUCCESS:
            return;
        case PlannerResultCode::PLANNER_CANCELED:
            throw common::PlannerCancelled("Planner " + planner_id +
                                           " was cancelled");
        case PlannerResultCode::PLANNER_BLOCKED_START:
            throw common::StartOccupied("Start is occupied");
        case PlannerResultCode::PLANNER_BLOCKED_GOAL:
            throw common::GoalOccupied("Goal is occupied");
        case PlannerResultCode::PLANNER_NO_PATH_FOUND:
        case PlannerResultCode::PLANNER_EMPTY_PATH:
            throw common::NoValidPathCouldBeFound("Planner " + planner_id +
                                                  " failed to find a path");
        case PlannerResultCode::PLANNER_PAT_EXCEEDED:
            throw common::PlannerTimedOut("Planner " + planner_id +
                                          " exceeded allowed planning time");
        case PlannerResultCode::PLANNER_TF_ERROR:
            throw common::PlannerTFError("Planner " + planner_id +
                                         " reported a TF error");
        case PlannerResultCode::PLANNER_INVALID_PLUGIN:
        case PlannerResultCode::PLANNER_NOT_INITIALIZED:
            throw common::InvalidPlanner("Planner id " + planner_id +
                                         " is invalid or not initialized");
        default:
            throw common::PlannerException("Planner " + planner_id +
                                           " failed with code " +
                                           std::to_string(return_code));
    }
}

}  // namespace

PlannerServer::PlannerServer(const proto::PlannerOptions& options)
    : options_{options} {
    costmap_wrapper_ = std::make_shared<map::costmap_2d::Costmap2DWrapper>(
        options_.costmap(), kCostmapTopicName);
    if (!costmap_wrapper_) {
        AFATAL << "Failed to configure costmap wrapper.";
        return;
    }

    costmap_ = costmap_wrapper_->getCostmap();

    default_planner_id_ = options_.default_planner_id().empty()
                              ? "navfn_planner"
                              : options_.default_planner_id();

    LoadPlannerPlugins();

    const double expected_planner_frequency =
        options_.expected_planner_frequency();
    if (expected_planner_frequency > 0.0) {
        max_planner_duration_ = 1.0 / expected_planner_frequency;
    } else {
        AWARN << "expected_planner_frequency is " << expected_planner_frequency
              << " Hz; must be > 0 to enable duration overrun warnings.";
        max_planner_duration_ = 0.0;
    }

    costmap_wrapper_->Start();

    node_ = autolink::CreateNode(kPlannerServerNodeName);
    if (!node_) {
        AWARN << "PlannerServer: autolink node creation failed; "
                 "action/service endpoints disabled.";
        return;
    }

    default_smoother_id_ = options_.default_smoother_id().empty()
                               ? "simple_smoother"
                               : options_.default_smoother_id();
    default_smoother_ = std::make_shared<utils::SimpleSmoother>(
        default_smoother_id_, costmap_wrapper_, options_.simple_smoother());

    RegisterAutolinkEndpoints();
}

PlannerServer::~PlannerServer() {
    if (compute_path_to_pose_server_) {
        compute_path_to_pose_server_->Deactivate();
        compute_path_to_pose_server_.reset();
    }
    if (compute_path_through_poses_server_) {
        compute_path_through_poses_server_->Deactivate();
        compute_path_through_poses_server_.reset();
    }
    if (smooth_path_server_) {
        smooth_path_server_->Deactivate();
        smooth_path_server_.reset();
    }
    path_valid_service_.reset();
    clear_costmap_service_.reset();
    get_plan_service_.reset();
    map_reader_.reset();
    plan_writer_.reset();
    correlated_plan_writer_.reset();
    far_graph_visualizer_.reset();
    if (costmap_wrapper_) {
        costmap_wrapper_->SetMapPublishCallback(nullptr);
    }
    costmap_writer_.reset();
    node_.reset();

    planners_.clear();

    if (costmap_wrapper_) {
        costmap_wrapper_->Stop();
    }
}

void PlannerServer::LoadPlannerPlugins() {
    if (plugins_loaded_) {
        return;
    }

    planner_ids_.clear();
    planners_.clear();
    planner_ids_concat_.clear();

    std::vector<std::string> plugin_entries;
    if (options_.planner_plugins_size() > 0) {
        plugin_entries.reserve(
            static_cast<size_t>(options_.planner_plugins_size()));
        for (const auto& entry : options_.planner_plugins()) {
            plugin_entries.push_back(entry);
        }
    } else {
        plugin_entries = {"navfn_planner", "dijkstra_planner"};
    }

    LoadExternalPlugins(options_);

    const auto specs = ParsePluginSpecs(plugin_entries);
    std::unordered_map<std::string,
                       std::shared_ptr<planner::far_planner::FarPlanner>>
        far_owners;
    bool needs_tare_owner = false;
    for (const auto& spec : specs) {
        const auto type = ResolvePlannerClass(spec.type);
        if (type == "FarPlanner" && !far_owners.count(spec.id)) {
            far_owners.emplace(spec.id,
                                 std::make_shared<planner::far_planner::FarPlanner>(
                                     options_, spec.id, costmap_wrapper_));
        } else if (type == "TarePlanner") {
            needs_tare_owner = true;
        }
    }
    std::shared_ptr<planner::far_planner::FarPlanner> tare_far;
    if (needs_tare_owner) {
        const std::string far_id =
            options_.tare_planner().has_far_planner_id()
                ? options_.tare_planner().far_planner_id()
                : "far_planner";
        const auto owner = far_owners.find(far_id);
        if (owner == far_owners.end()) {
            AFATAL
                << "TARE compatibility requires configured FarPlanner id: "
                << far_id;
            return;
        }
        tare_far = owner->second;
    }

    for (const auto& spec : specs) {
        if (planners_.count(spec.id) > 0) {
            AWARN << "Duplicate planner plugin id ignored: " << spec.id;
            continue;
        }
        if (!IsPlannerClassRegistered(spec.type)) {
            AFATAL << "Unknown planner plugin type: " << spec.type
                   << " for id: " << spec.id;
            return;
        }

        auto far_owner = tare_far;
        if (ResolvePlannerClass(spec.type) == "FarPlanner") {
            far_owner = far_owners.at(spec.id);
        }
        auto planner_instance = CreatePlannerInstance(
            spec.type, options_, spec.id, costmap_wrapper_, far_owner);
        if (!planner_instance) {
            AFATAL << "Failed to create planner plugin: " << spec.id;
            return;
        }

        planners_.insert({spec.id, planner_instance});
        planner_ids_.push_back(spec.id);
        if (!planner_ids_concat_.empty()) {
            planner_ids_concat_ += ", ";
        }
        planner_ids_concat_ += spec.id;
        AINFO << "Created planner plugin: " << spec.id
              << " (type = " << spec.type << ")";
    }

    if (planners_.empty()) {
        AFATAL << "No planner plugins loaded";
        return;
    }

    if (default_planner_id_.empty() ||
        planners_.find(default_planner_id_) == planners_.end()) {
        default_planner_id_ = planner_ids_.front();
    }

    plugins_loaded_ = true;
    AINFO << "PlannerServer has " << planners_.size()
          << " planners available: " << planner_ids_concat_
          << " (default: " << default_planner_id_ << ")";
}

void PlannerServer::SetPathUpdateCallback(PathUpdateCallback callback) {
    path_update_callback_ = std::move(callback);
}

common::GlobalPlanner::SharedPtr PlannerServer::GetPlanner(
    const std::string& planner_id) const {
    const auto& id = planner_id.empty() ? default_planner_id_ : planner_id;
    const auto instance = planners_.find(id);
    return instance == planners_.end() ? nullptr : instance->second;
}

void PlannerServer::PublishCorrelatedPlan(
    const automsgs::msgs::nav_msgs::Path& path, const std::string& request_id) {
    if (!correlated_plan_writer_) {
        return;
    }
    nav_proto::CorrelatedPlan msg;
    msg.set_request_id(request_id);
    *msg.mutable_path() = path;
    correlated_plan_writer_->Write(msg);
}

void PlannerServer::PublishPlan(const automsgs::msgs::nav_msgs::Path& path,
                                const std::string& request_id) {
    PublishCorrelatedPlan(path, request_id);
    if (plan_writer_) {
        plan_writer_->Write(path);
        AINFO_EVERY(25) << "nav plan publish poses=" << path.poses_size()
                        << " topic=" << kPlanTopicName
                        << " frame=" << path.header().frame_id();
    }
    if (path_update_callback_) {
        path_update_callback_(path);
    }
}

void PlannerServer::PublishFarGraph(const std::string& planner_id) {
    if (!far_graph_visualizer_) {
        return;
    }
    const auto vista = ResolveFarOwner(GetPlanner(planner_id));
    if (!vista) {
        return;
    }
    const auto routes = vista->SharedRoutePlanner();
    if (!routes) {
        return;
    }
    std::string frame_id = "map";
    if (const auto map = vista->LatestMapView();
        map && !map->frame_id.empty()) {
        frame_id = map->frame_id;
    }
    const auto graph = routes->SharedGraph();
    if (!graph) {
        return;
    }
    const auto polygons = routes->SharedPolygons();
    const auto route = vista->LastRoute();
    const bool published =
        far_graph_visualizer_->Publish(
            *graph, polygons ? *polygons : automsgs::msgs::visualization_msgs::PolygonArray{},
            route, frame_id);
    AINFO_EVERY(5) << "VISTA_GRAPH publish nodes=" << graph->nodes_size()
                   << " edges=" << planner::far_planner::FarRoutePlanner::CountEdges(*graph)
                   << " route=" << (route ? route->path.poses_size() : 0)
                   << " accepted=" << published;
}

automsgs::msgs::nav_msgs::Path PlannerServer::GetPlan(
    const automsgs::msgs::geometry_msgs::PoseStamped& start,
    const automsgs::msgs::geometry_msgs::PoseStamped& goal,
    const std::string& planner_id, std::function<bool()> cancel_checker) {
    automsgs::msgs::nav_msgs::Path path;
    automsgs::msgs::geometry_msgs::PoseStamped start_pose = start;
    if (!ResolveFarOwner(GetPlanner(planner_id))) {
        MaybeSnapOccupiedStart(costmap_, start_pose);
    }
    AINFO_EVERY(10)
        << "nav plan try planner=" << planner_id << " from="
        << ::autonomy::common::NavXY{start_pose.pose().position().x(),
                                     start_pose.pose().position().y()}
        << " to="
        << ::autonomy::common::NavXY{goal.pose().position().x(),
                                     goal.pose().position().y()}
        << " frames=" << start_pose.header().frame_id() << ","
        << goal.header().frame_id();

    uint32_t return_code = 0;
    std::string resolved_planner_id = planner_id;
    try {
        if (planners_.find(planner_id) != planners_.end()) {
            return_code = planners_[planner_id]->CreatePlan(
                start_pose, goal, path, cancel_checker);
        } else if (planners_.size() == 1 && planner_id.empty()) {
            resolved_planner_id = planners_.begin()->first;
            AWARN << "No planner specified; using " << resolved_planner_id;
            return_code = planners_[resolved_planner_id]->CreatePlan(
                start_pose, goal, path, cancel_checker);
        } else {
            throw common::InvalidPlanner(
                "Planner id " + planner_id +
                " is invalid. Available: " + planner_ids_concat_);
        }
    } catch (...) {
        // The route graph is still useful when the requested endpoints are
        // rejected. Publish its admitted snapshot without manufacturing a
        // route.
        try {
            PublishFarGraph(resolved_planner_id);
        } catch (...) {
        }
        throw;
    }

    AINFO << "nav plan result planner=" << resolved_planner_id
          << " code=" << return_code;
    // A blocked start/goal still leaves a valid, newly admitted graph. Avoid
    // showing an empty Vista channel merely because this route failed.
    if (return_code != static_cast<uint32_t>(proto::PLANNER_SUCCESS))
        PublishFarGraph(resolved_planner_id);
    ThrowOnPlannerResultCode(return_code, resolved_planner_id);
    PublishFarGraph(resolved_planner_id);
    return path;
}

void PlannerServer::WaitForCostmap() {
    if (costmap_wrapper_ == nullptr) {
        return;
    }
    // Static /map at 1 Hz and a briefly stale obstacle layer must not block
    // ComputePath. If a grid exists, plan immediately with the last map.
    if (costmap_wrapper_->getCostmap() != nullptr &&
        costmap_wrapper_->getCostmap()->getSizeInCellsX() > 0) {
        return;
    }
    const double timeout_sec = options_.costmap_update_timeout();
    const auto waiting_start = std::chrono::steady_clock::now();

    while (!costmap_wrapper_->isCurrent()) {
        if (costmap_wrapper_->getCostmap() != nullptr &&
            costmap_wrapper_->getCostmap()->getSizeInCellsX() > 0) {
            return;
        }
        const double elapsed =
            std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                          waiting_start)
                .count();
        if (timeout_sec > 0.0 && elapsed > timeout_sec) {
            throw common::PlannerTimedOut(
                "Costmap timed out waiting for update");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}

bool PlannerServer::TransformPosesToGlobalFrame(
    automsgs::msgs::geometry_msgs::PoseStamped& curr_start,
    automsgs::msgs::geometry_msgs::PoseStamped& curr_goal) {
    if (!costmap_wrapper_) {
        return false;
    }

    NormalizePoseFrame(curr_start, costmap_wrapper_->getGlobalFrameID());
    NormalizePoseFrame(curr_goal, costmap_wrapper_->getGlobalFrameID());

    automsgs::msgs::geometry_msgs::PoseStamped transformed_start;
    automsgs::msgs::geometry_msgs::PoseStamped transformed_goal;
    if (!costmap_wrapper_->transformPoseToGlobalFrame(curr_start,
                                                      transformed_start) ||
        !costmap_wrapper_->transformPoseToGlobalFrame(curr_goal,
                                                      transformed_goal)) {
        return false;
    }

    curr_start = transformed_start;
    curr_goal = transformed_goal;
    return true;
}

bool PlannerServer::ValidatePath(
    const automsgs::msgs::geometry_msgs::PoseStamped& curr_goal,
    const automsgs::msgs::nav_msgs::Path& path, const std::string& planner_id) {
    if (path.poses().empty()) {
        AWARN << "nav plan empty planner=" << planner_id << " to="
              << ::autonomy::common::NavXY{curr_goal.pose().position().x(),
                                           curr_goal.pose().position().y()};
        return false;
    }

    // Lethal (254) only, cell center. NavFn already planned on this grid;
    // a full footprint raster hits Habitat corridor walls from 253 cells and
    // aborted /compute_path_to_pose right after code=0.
    if (!IsPathValid(path, map::costmap_2d::LETHAL_OBSTACLE,
                     /*consider_unknown_as_obstacle=*/false)) {
        AWARN << "nav plan collide planner=" << planner_id << " to="
              << ::autonomy::common::NavXY{curr_goal.pose().position().x(),
                                           curr_goal.pose().position().y()};
        return false;
    }

    AINFO << "nav plan ok planner=" << planner_id
          << " poses=" << path.poses_size() << " to="
          << ::autonomy::common::NavXY{curr_goal.pose().position().x(),
                                       curr_goal.pose().position().y()};
    return true;
}

bool PlannerServer::IsPathValid(const automsgs::msgs::nav_msgs::Path& path,
                                uint8_t max_cost,
                                bool consider_unknown_as_obstacle,
                                PathValidResponse* strict_result,
                                bool check_from_start) const {
    if (strict_result) {
        strict_result->clear_invalid_pose_indices();
        strict_result->set_strict_validation_performed(false);
    }
    if (path.poses().empty()) {
        return false;
    }
    if (!costmap_wrapper_ || !costmap_) {
        return false;
    }

    automsgs::msgs::geometry_msgs::PoseStamped current_pose;
    unsigned int closest_point_index = 0;
    if (!costmap_wrapper_->getRobotPose(current_pose)) {
        return !strict_result;
    }

    float closest_distance = std::numeric_limits<float>::max();
    const auto& current_point = current_pose.pose().position();
    if (strict_result &&
        (path.header().frame_id() != costmap_wrapper_->getGlobalFrameID() ||
         !std::isfinite(current_point.x()) || !std::isfinite(current_point.y()))) {
        return false;
    }
    for (int i = 0; i < path.poses_size(); ++i) {
        const auto& point = path.poses(i).pose().position();
        if (strict_result && (!std::isfinite(point.x()) || !std::isfinite(point.y()))) {
            return false;
        }
        if (strict_result && check_from_start) continue;
        const float distance = static_cast<float>(utils::EuclideanDistance(
            current_point, path.poses(i).pose().position()));
        if (distance < closest_distance) {
            closest_point_index = static_cast<unsigned int>(i);
            closest_distance = distance;
        }
    }

    if (strict_result) strict_result->set_strict_validation_performed(true);
    std::unique_lock<map::costmap_2d::Costmap2D::mutex_t> lock(
        *(costmap_->getMutex()));

    unsigned int mx = 0;
    unsigned int my = 0;
    unsigned int cost = map::costmap_2d::FREE_SPACE;

    for (size_t i = closest_point_index; i < path.poses_size(); ++i) {
        const auto& position = path.poses(i).pose().position();
        const float dist_from_robot = static_cast<float>(
            utils::EuclideanDistance(current_point, position));
        // NavFn forces the start cell free; skip the occupied blob around the
        // robot so a legal remainder is not rejected.
        if (!strict_result && dist_from_robot < 1.0f) {
            continue;
        }
        if (!costmap_->worldToMap(position.x(), position.y(), mx, my)) {
            cost = map::costmap_2d::LETHAL_OBSTACLE;
        } else {
            cost = costmap_->getCost(mx, my);
        }

        if (cost == map::costmap_2d::NO_INFORMATION &&
            consider_unknown_as_obstacle) {
            cost = map::costmap_2d::LETHAL_OBSTACLE;
        } else if (cost == map::costmap_2d::NO_INFORMATION) {
            cost = map::costmap_2d::FREE_SPACE;
        }

        if (cost >= max_cost || cost == map::costmap_2d::LETHAL_OBSTACLE) {
            if (!strict_result) return false;
            strict_result->add_invalid_pose_indices(static_cast<int>(i));
            // Only unsent strips need the far boundary for a bypass.
            if (!check_from_start) return false;
        }
    }

    return !strict_result || strict_result->invalid_pose_indices_size() == 0;
}

void PlannerServer::ClearEntireCostmap() {
    if (!costmap_wrapper_) {
        AWARN << "PlannerServer: clear costmap ignored (no costmap)";
        return;
    }
    costmap_wrapper_->resetLayers();
    AINFO_EVERY(5) << "PlannerServer: global costmap cleared";
}

}  // namespace planning
}  // namespace autonomy
