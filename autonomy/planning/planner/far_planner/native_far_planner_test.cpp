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
 * @file native_far_planner_test.cpp
 * @brief FAR plugin contracts, graph exchange and AutoSim replay probe.
 */

#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>
#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/map/costmap_2d/cost_values.hpp"
#include "autonomy/map/costmap_2d/costmap_2d.hpp"
#include "autonomy/planning/planner/far_planner/graph_msger.hpp"
#include "autonomy/planning/planner/far_planner/far_planner.hpp"
#include "autonomy/task/exploration/integration/far_path_provider.hpp"

namespace v = autonomy::planning::planner::far_planner;
namespace m = autonomy::map::costmap_2d;
namespace p = autonomy::planning::proto;
namespace e = autonomy::task::exploration;
using Pose = automsgs::msgs::geometry_msgs::PoseStamped;
using Path = automsgs::msgs::nav_msgs::Path;

namespace {
void Require(bool ok,const char* why) { if (!ok) throw std::runtime_error(why); }
void InitializeMap(m::Costmap2D& map, unsigned width, unsigned height, double resolution) {
    /*
     * The native checkout defines default construction and resizeMap. Its
     * dimension constructor is declared but has no implementation; fixtures
     * use the implemented API without changing the protected map module.
     */
    map.resizeMap(width, height, resolution, 0, 0);
    for (unsigned y = 0; y < height; ++y) {
        for (unsigned x = 0; x < width; ++x) {
            map.setCost(x, y, m::FREE_SPACE);
        }
    }
}
Pose At(double x,double y,double yaw=0,const std::string& frame="map") {
    Pose pose; pose.mutable_header()->set_frame_id(frame);
    pose.mutable_pose()->mutable_position()->set_x(x);
    pose.mutable_pose()->mutable_position()->set_y(y);
    pose.mutable_pose()->mutable_orientation()->set_z(std::sin(yaw/2));
    pose.mutable_pose()->mutable_orientation()->set_w(std::cos(yaw/2)); return pose;
}
v::FarPlannerSettings Settings() {
    v::FarPlannerSettings settings; settings.safety.robot_radius=.1;
    settings.safety.horizontal_margin=0; return settings;
}
void NativeSnapshotOwnership() {
    m::Costmap2D map; InitializeMap(map, 20, 20, .1); v::MapHandler reader;
    const auto a=reader.Read(map,"map");
    Require(a.source_stamp==0 && !a.mapping_synchronized && !a.has_height_evidence,
            "a native read must not manufacture fresh observations, fusion or 3D clearance");
    map.setCost(4,4,m::LETHAL_OBSTACLE);
    auto b=reader.Read(map,"map");
    Require(a.grid->At(4,4).state==autonomy::navigation::CellState::kFree,
            "the old native snapshot must own immutable content");
    Require(b.grid->At(4,4).state==autonomy::navigation::CellState::kOccupied &&
            b.geometry_revision>a.geometry_revision,"content changes advance geometry");
    const auto c=reader.Read(map,"map");
    Require(c.geometry_revision==b.geometry_revision && c.dirty_regions.empty(),
            "reading again does not fabricate a geometric update");
    v::CostmapReadMetadata meta; meta.alignment_id=5;
    meta.observation_cut.Include(autonomy::perception::SensorKind::kLidar,9);
    const auto d=reader.Read(map,"map",meta);
    Require(d.map_epoch>c.map_epoch && d.observation_cut.sequence[0]==9 &&
            !d.mapping_synchronized,"realignment and source cut are explicit independent evidence");
}
void NativePlannerMetrics() {
    m::Costmap2D map;
    InitializeMap(map, 20, 20, .2);
    for (unsigned y = 8; y <= 10; ++y) {
        for (unsigned x = 8; x <= 10; ++x) map.setCost(x, y, m::LETHAL_OBSTACLE);
    }
    v::MapHandler reader;
    v::FarPlanner planner;
    planner.Configure({}, "far_planner", [&] { return reader.Read(map, "map"); },
                      Settings());
    Path path;
    Require(planner.CreatePlan(At(.7, .7), At(2.5, .7), path, {}) ==
                p::PLANNER_SUCCESS,
            "metric fixture did not produce a native plan");
    const auto metrics = planner.SharedRoutePlanner()->Metrics();
    Require(metrics.updates >= 1 && metrics.queries >= 1,
            "planner metrics did not count an update and a query");
    Require(metrics.nodes > 0 && metrics.edges > 0 &&
                metrics.covered_nodes <= metrics.nodes,
            "planner metrics did not capture the published graph scale");
    Require(metrics.last_update_ms >= 0.0 && metrics.last_query_ms >= 0.0 &&
                metrics.total_update_ms >= metrics.last_update_ms &&
                metrics.total_query_ms >= metrics.last_query_ms,
            "planner metrics contain an invalid duration");
}
void GlobalPlannerContractAndSharing() {
    m::Costmap2D map; InitializeMap(map, 30, 20, .2); v::MapHandler reader;
    v::FarPlanner planner; Path path; path.add_poses()->CopyFrom(At(99,99));
    Require(planner.CreatePlan(At(.7,.7),At(5.1,.7),path,{})==p::PLANNER_NOT_INITIALIZED &&
            !path.poses_size(),"unconfigured native plugin clears stale output");
    planner.Configure({ },"far_planner",[&]{return reader.Read(map,"map");},Settings());
    auto shared=planner.SharedRoutePlanner(); e::FarPathProvider exploration(shared);
    autonomy::planning::common::GlobalPlanner& native=planner;
    const Pose start=At(.7,.7,-.2),goal=At(5.1,.7,.8);
    Require(native.CreatePlan(start,goal,path,{})==p::PLANNER_SUCCESS && path.poses_size()>=2,
            "the real GlobalPlanner interface returns a native Protobuf path");
    Require(path.header().frame_id()=="map" &&
            path.poses(0).pose().SerializeAsString()==start.pose().SerializeAsString() &&
            path.poses(path.poses_size()-1).pose().SerializeAsString()==goal.pose().SerializeAsString(),
            "native endpoints and requested observation headings survive serialization");
    Require(exploration.planner()==shared && exploration.Evidence()->map_epoch==planner.LastRoute()->map_epoch,
            "exploration reuses the exact same updated FAR graph instance");
    Require(!planner.LastRoute()->execution_verified,"global path success never certifies execution");
    Require(native.CreatePlan(start,At(5.1,.7,0,"odom"),path,{})==p::PLANNER_TF_ERROR && !path.poses_size(),
            "mixed coordinate frames cannot publish a path");
    Pose invalid=goal;invalid.mutable_pose()->mutable_position()->set_x(std::numeric_limits<double>::quiet_NaN());
    Require(native.CreatePlan(start,invalid,path,{})==p::PLANNER_INVALID_GOAL,
            "invalid native goal is reported distinctly");
    Require(native.CreatePlan(start,goal,path,[]{return true;})==p::PLANNER_CANCELED &&
            !path.poses_size() && !planner.LastRoute(),"cancellation cannot retain the previous plan");
    planner.SetMapViewSource([]()->std::optional<autonomy::perception::MapReadView>{throw 17;});
    Require(native.CreatePlan(start,goal,path,{})==p::PLANNER_INTERNAL_ERROR && !path.poses_size(),
            "a non-standard callback exception cannot publish a partial native path");
}
void DoorFallbackAndOldEpoch() {
    m::Costmap2D map; InitializeMap(map, 30, 20, .2); v::MapHandler reader;
    for(unsigned y=0;y<20;++y)if(y<8 || y>11)map.setCost(15,y,m::LETHAL_OBSTACLE);
    auto view=reader.Read(map,"map"); v::FarPlanner planner; auto settings=Settings();settings.maximum_nodes=1;
    planner.Configure({ },"far_planner",[&]{return view;},settings);
    Path path; const auto start=At(.7,.7),goal=At(5.1,.7);
    Require(planner.CreatePlan(start,goal,path,{})==p::PLANNER_SUCCESS &&
            planner.LastRoute()->used_grid_fallback,"native sparse-graph failure uses the safe grid route");
    for(unsigned y=8;y<=11;++y)map.setCost(15,y,m::LETHAL_OBSTACLE);
    view=reader.Read(map,"map");
    Require(planner.CreatePlan(start,goal,path,{})==p::PLANNER_NO_PATH_FOUND && !path.poses_size(),
            "a newly sealed doorway invalidates the native path");
    for(unsigned y=8;y<=11;++y)map.setCost(15,y,m::FREE_SPACE);
    const auto old=view; v::CostmapReadMetadata metadata;metadata.alignment_id=7;
    view=reader.Read(map,"map",metadata);
    Require(planner.CreatePlan(start,goal,path,{})==p::PLANNER_SUCCESS,"removed obstacle restores a native route");
    const auto current_epoch=planner.SharedRoutePlanner()->GraphSnapshot().map_epoch;
    view=old;
    Require(planner.CreatePlan(start,goal,path,{})==p::PLANNER_TF_ERROR && !path.poses_size() &&
            planner.SharedRoutePlanner()->GraphSnapshot().map_epoch==current_epoch,
            "old map epochs cannot roll back the shared graph or escape as plans");
}
void GoalAdjustmentAndFreeNav() {
    m::Costmap2D map; InitializeMap(map, 40, 20, .2);
    v::MapHandler reader;
    v::FarPlanner planner;
    planner.Configure({}, "far_planner", [&] { return reader.Read(map, "map"); }, Settings());
    Path path;
    const auto open_goal = At(7.1, .7);
    Require(planner.CreatePlan(At(.7, .7), open_goal, path, {}) == p::PLANNER_SUCCESS &&
            path.poses_size() >= 2, "open-space goal did not use a free-nav route");
    Require(!planner.LastRoute()->used_grid_fallback,
            "open-space free-nav unnecessarily used the grid fallback");
    Require(planner.CreatePlan(At(.75, .7), open_goal, path, {}) == p::PLANNER_SUCCESS &&
            planner.LastRoute()->used_momentum,
            "small forward motion did not reuse the verified momentum path");

    /*
     * A goal inside an obstacle must be reprojected to a nearby safe free cell.
     */
    map.setCost(20, 10, m::LETHAL_OBSTACLE);
    const auto blocked_goal = At(4.1, 2.1);
    Require(planner.CreatePlan(At(.7, .7), blocked_goal, path, {}) == p::PLANNER_SUCCESS,
            "blocked goal was not reprojected into free space");
    Require(planner.LastRoute()->goal_adjusted &&
            planner.LastRoute()->goal_adjust_distance > 1e-6,
            "blocked goal adjustment was not reported");
    Require(path.poses_size() >= 2, "adjusted goal produced no route");
}

void NativePluginFactory() {
    using Base=autonomy::planning::common::GlobalPlanner;
    auto* pm=autolink::plugin_manager::PluginManager::Instance();
    Require(pm->RegisterInProcessClass<Base>("FarPlanner"),"native manager registers the in-process FAR class");
    auto instance=pm->CreateInstance<Base>("FarPlanner");
    Require(instance && dynamic_cast<v::FarPlanner*>(instance.get()),
            "native plugin manager creates FAR through the real GlobalPlanner base");
    Path path;Require(instance->CreatePlan(At(.7,.7),At(1,.7),path,{})==p::PLANNER_NOT_INITIALIZED,
                     "factory construction alone cannot bypass configuration");
}
void ReentrantCallbacksAndConfigurationChange() {
    m::Costmap2D map; InitializeMap(map, 30, 20, .2); v::MapHandler reader;
    v::FarPlanner planner; Path path;
    planner.Configure({}, "far_planner", [&] {
        Require(planner.SharedRoutePlanner() != nullptr, "map callback can read native planner state");
        planner.LatestMapView(); planner.LastRoute();
        return reader.Read(map, "map");
    }, Settings());
    auto canceled = [&] {
        planner.LastRoute(); planner.LatestMapView();
        planner.SharedRoutePlanner()->GraphSnapshot();
        return false;
    };
    Require(planner.CreatePlan(At(.7,.7), At(5.1,.7), path, canceled) == p::PLANNER_SUCCESS,
            "map and cancellation callbacks can reenter both native and route state without deadlock");
    planner.SetMapViewSource([&] {
        planner.SetMapViewSource([&]{ return reader.Read(map, "map"); });
        return reader.Read(map, "map");
    });
    Require(planner.CreatePlan(At(.7,.7), At(5.1,.7), path, {}) == p::PLANNER_CANCELED &&
            !path.poses_size(), "configuration changes cannot publish a path from the old source contract");
    Require(planner.CreatePlan(At(.7,.7), At(5.1,.7), path, canceled) == p::PLANNER_SUCCESS,
            "the next request uses the replacement source and remains operational");
}
void LockedNativeRead() {
    m::Costmap2D map; InitializeMap(map, 10, 10, .1); v::MapHandler reader;
    std::atomic<bool> stop{false};
    std::thread writer([&]{unsigned char state=m::FREE_SPACE;while(!stop.load()) {
        std::unique_lock<m::Costmap2D::mutex_t> lock(*map.getMutex());
        state=state==m::FREE_SPACE?m::LETHAL_OBSTACLE:m::FREE_SPACE;
        for(unsigned y=0;y<10;++y)for(unsigned x=0;x<10;++x)map.setCost(x,y,state);
    }});
    bool coherent=true;
    try {for(unsigned n=0;n<30;++n) {
        const auto view=reader.Read(map,"map"); const auto expected=view.grid->At(0,0).state;
        for(int y=0;y<10;++y)for(int x=0;x<10;++x)coherent=coherent && view.grid->At(x,y).state==expected;
    }} catch (...) {stop=true;writer.join();throw;}
    stop=true;writer.join();Require(coherent,"native snapshots must not contain torn concurrent updates");
}

/**
 * @brief Text map produced by the autosim 3D-LiDAR validation harness.
 */
struct LidarReplayMap {
    int width = 0;
    int height = 0;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::vector<std::string> rows;
};

/**
 * @brief Parse the VISTA2D v1 text lattice; rejects truncated or ragged maps.
 */
bool ReadLidarReplayMap(const std::string& path, LidarReplayMap* map) {
    std::ifstream input(path);
    if (!input) return false;
    std::string tag;
    int version = 0;
    if (!(input >> tag >> version) || tag != "VISTA2D" || version != 1) return false;
    if (!(input >> map->width >> map->height >> map->resolution >> map->origin_x >>
          map->origin_y)) return false;
    if (map->width <= 0 || map->height <= 0 || !(map->resolution > 0.0) ||
        map->width > 20000 || map->height > 20000) return false;
    map->rows.resize(static_cast<std::size_t>(map->height));
    for (auto& row : map->rows) {
        if (!(input >> row) || static_cast<int>(row.size()) != map->width) return false;
    }
    return true;
}

/**
 * @brief Command-line contract of the LiDAR replay probe.
 */
struct ReplayOptions {
    // VISTA2D lattice path.
    std::string map_path;

    // Optional JSON evidence path.
    std::string json_path;

    // Optional route polyline path.
    std::string route_path;

    // Optional FARGRAPH dump path.
    std::string graph_path;

    // Optional exact contour-polygon dump path.
    std::string polygon_path;

    // Route origin in the map frame.
    v::Pose2d start;

    // Requested route terminus.
    v::Pose2d goal;

    // Enable the FAR contour topology filter.
    bool topology_filter = false;

    // Use the pixel-domain FAR contour detector.
    bool image_contours = false;

    // Dynamic-graph near-set radius, metres.
    double near_distance = 12.0;

    // Split the map into growing batches for update.
    int stream_frames = 1;
};

/**
 * @brief Parse replay flags before touching any file.
 */
ReplayOptions ParseReplayOptions(int argc, char** argv) {
    ReplayOptions options;
    bool has_start = false;
    bool has_goal = false;
    for (int i = 1; i < argc; ++i) {
        const std::string argument = argv[i];
        auto next = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                throw std::invalid_argument(std::string("missing value for ") + flag);
            }
            return argv[++i];
        };
        if (argument == "--far-map" || argument == "--vista-map") {
            options.map_path = next(argument.c_str());
        } else if (argument == "--json") {
            options.json_path = next("--json");
        } else if (argument == "--route") {
            options.route_path = next("--route");
        } else if (argument == "--graph") {
            options.graph_path = next("--graph");
        } else if (argument == "--polygons") {
            options.polygon_path = next("--polygons");
        } else if (argument == "--stream-frames") {
            options.stream_frames = std::stoi(next("--stream-frames"));
        } else if (argument == "--near-distance") {
            options.near_distance = std::stod(next("--near-distance"));
        } else if (argument == "--image-contours") {
            options.image_contours = true;
        } else if (argument == "--topology-filter") {
            options.topology_filter = true;
        } else if (argument == "--start" || argument == "--goal") {
            if (i + 2 >= argc) {
                throw std::invalid_argument("missing pair for " + argument);
            }
            v::Pose2d pose;
            pose.x = std::stod(argv[++i]);
            pose.y = std::stod(argv[++i]);
            (argument == "--start" ? options.start : options.goal) = pose;
            (argument == "--start" ? has_start : has_goal) = true;
        } else {
            throw std::invalid_argument("unknown replay argument " + argument);
        }
    }
    if (options.map_path.empty() || !has_start || !has_goal) {
        throw std::invalid_argument("replay needs --vista-map, --start and --goal");
    }
    return options;
}

/**
 * @brief Decode the text lattice into the native route-model GridMap.
 */
autonomy::navigation::GridMap BuildReplayGrid(const LidarReplayMap& source) {
    autonomy::navigation::GridMap grid(source.width, source.height, source.resolution,
                                       source.origin_x, source.origin_y, "map");
    for (int y = 0; y < source.height; ++y) {
        const std::string& row = source.rows[static_cast<std::size_t>(y)];
        for (int x = 0; x < source.width; ++x) {
            autonomy::navigation::GridCell decoded;
            const char cell = row[static_cast<std::size_t>(x)];
            decoded.state = cell == '#' ? autonomy::navigation::CellState::kOccupied
                          : cell == '.' ? autonomy::navigation::CellState::kFree
                                        : autonomy::navigation::CellState::kUnknown;
            if (decoded.state == autonomy::navigation::CellState::kFree) {
                decoded.floor_height = 0.0;
                decoded.ceiling_height = std::numeric_limits<double>::infinity();
            }
            grid.Set(x, y, decoded);
        }
    }
    return grid;
}

/**
 * @brief Persist the route as portable world-coordinate text.
 */
void WriteRouteFile(const std::string& path, const v::FarRoute& route) {
    if (path.empty()) return;
    std::ofstream output(path);
    output << std::setprecision(6);
    for (const auto& pose : route.path.poses) output << pose.x << ' ' << pose.y << '\n';
}

/**
 * @brief Persist vertices and chords for offline rendering and review.
 */
void WriteGraphFile(const std::string& path, const v::VisibilityGraph& graph) {
    if (path.empty()) return;
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot write " + path);
    output << v::ExportGraph(graph);
}

/**
 * @brief Persist exact contour polygons for boundary/hull rendering.
 */
void WritePolygonFile(const std::string& path, const v::VisibilityGraph& graph) {
    if (path.empty()) return;
    std::ofstream output(path);
    if (!output) throw std::runtime_error("cannot write " + path);
    output << std::setprecision(9) << "FARPOLY 1\n";
    for (const auto& entry : graph.polygons) {
        const auto& polygon = entry.second;
        output << "P " << entry.first << ' ' << (polygon.hole ? 1 : 0) << ' '
               << (polygon.pillar ? 1 : 0) << ' '
               << (polygon.robot_inside ? 1 : 0) << ' '
               << polygon.vertices.size();
        for (const auto& vertex : polygon.vertices) {
            output << ' ' << vertex.x << ' ' << vertex.y;
        }
        output << '\n';
    }
}

/**
 * @brief Encode one plan result as a single-line JSON record.
 */
std::string BuildPlanJson(const ReplayOptions& options, const v::FarRoute& route,
                          const v::VisibilityGraph& graph,
                          const v::GraphUpdateStats& update, long long update_ms,
                          long long elapsed_ms,
                          const LidarReplayMap& source) {
    std::size_t contour_edges = 0;
    std::size_t terrain_checked_edges = 0;
    std::size_t navpoint_nodes = 0;
    std::size_t active_nodes = 0;
    std::size_t near_nodes = 0;
    std::size_t wide_nodes = 0;
    std::size_t covered_nodes = 0;
    std::size_t finalized_nodes = 0;
    for (const auto& entry : graph.edges) {
        if (!entry.second.valid) continue;
        if (entry.second.contour_edge) ++contour_edges;
        if (entry.second.terrain_checked) ++terrain_checked_edges;
    }
    for (const auto& entry : graph.nodes) {
        if (entry.second.navpoint) ++navpoint_nodes;
        if (entry.second.active) ++active_nodes;
        if (entry.second.near_node) ++near_nodes;
        if (entry.second.wide_near) ++wide_nodes;
        if (entry.second.covered) ++covered_nodes;
        if (entry.second.finalized) ++finalized_nodes;
    }
    std::ostringstream json;
    json << std::setprecision(6) << std::boolalpha
         << "{\"success\":" << route.success
         << ",\"attempted\":" << route.attempted
         << ",\"goal_adjusted\":" << route.goal_adjusted
         << ",\"used_grid_fallback\":" << route.used_grid_fallback
         << ",\"used_momentum\":" << route.used_momentum
         << ",\"length\":" << route.length
         << ",\"poses\":" << route.path.poses.size()
         << ",\"nodes\":" << graph.nodes.size()
         << ",\"polygons\":" << graph.polygons.size()
         << ",\"edges\":" << graph.edges.size()
         << ",\"new_nodes\":" << update.new_nodes
         << ",\"new_edges\":" << update.new_edges
         << ",\"contour_edges\":" << contour_edges
         << ",\"terrain_checked_edges\":" << terrain_checked_edges
         << ",\"navpoint_nodes\":" << navpoint_nodes
         << ",\"active_nodes\":" << active_nodes
         << ",\"near_nodes\":" << near_nodes
         << ",\"wide_nodes\":" << wide_nodes
         << ",\"covered_nodes\":" << covered_nodes
         << ",\"finalized_nodes\":" << finalized_nodes
         << ",\"start\":[" << options.start.x << ',' << options.start.y << ']'
         << ",\"goal\":[" << options.goal.x << ',' << options.goal.y << ']'
         << ",\"elapsed_ms\":" << elapsed_ms
         << ",\"update_ms\":" << update_ms
         << ",\"map_cells\":" << static_cast<long long>(source.width) * source.height
         << ",\"map_resolution\":" << source.resolution << '}';
    return json.str();
}

/**
 * @brief Plan one route over an AutoSim LiDAR map and emit evidence.
 */
int ReplayFromLidarMap(int argc, char** argv) {
    const ReplayOptions options = ParseReplayOptions(argc, argv);
    LidarReplayMap source;
    if (!ReadLidarReplayMap(options.map_path, &source)) {
        throw std::runtime_error("unreadable VISTA2D lidar map " + options.map_path);
    }
    auto grid = BuildReplayGrid(source);
    autonomy::perception::MapReader reader;
    v::FarRoutePlannerOptions planner_options;
    planner_options.safety.robot_radius = .2;
    planner_options.safety.horizontal_margin = .05;
    planner_options.maximum_nodes = 8192;
    planner_options.topology_filter = options.topology_filter;
    planner_options.use_image_contours = options.image_contours;
    planner_options.dynamic.near_distance = options.near_distance;
    planner_options.dynamic.wide_distance =
        std::max(planner_options.dynamic.wide_distance, options.near_distance);
    v::FarRoutePlanner planner(planner_options);
    v::GraphUpdateStats update{};
    const auto update_started = std::chrono::steady_clock::now();
    if (options.stream_frames > 1) {
        std::vector<std::pair<int, int>> occupied;
        for (int y = 0; y < grid.height(); ++y)
            for (int x = 0; x < grid.width(); ++x)
                if (grid.At(x, y).state == autonomy::navigation::CellState::kOccupied)
                    occupied.push_back({x, y});
        for (int frame = 1; frame <= options.stream_frames; ++frame) {
            auto partial = grid;
            const std::size_t limit =
                occupied.size() * static_cast<std::size_t>(frame) /
                static_cast<std::size_t>(options.stream_frames);
            for (std::size_t index = limit; index < occupied.size(); ++index) {
                partial.Set(occupied[index].first, occupied[index].second,
                            {autonomy::navigation::CellState::kFree, 0.0});
            }
            const auto view = reader.Read(partial, static_cast<double>(frame), 1,
                                          static_cast<std::uint64_t>(frame));
            const auto stats = planner.Update(view, options.start);
            update.new_nodes += stats.new_nodes;
            update.new_edges += stats.new_edges;
            update.contour_edges += stats.contour_edges;
            update.terrain_checked_edges += stats.terrain_checked_edges;
            update.new_navpoints += stats.new_navpoints;
        }
    } else {
        const auto view = reader.Read(grid, 1.0, 1, 1);
        update = planner.Update(view, options.start);
    }
    const auto update_elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - update_started).count();
    const auto started = std::chrono::steady_clock::now();
    const auto route = planner.CreateRoute(options.start, options.goal);
    const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - started).count();
    const auto graph = planner.GraphSnapshot();
    WriteRouteFile(options.route_path, route);
    WriteGraphFile(options.graph_path, graph);
    WritePolygonFile(options.polygon_path, graph);
    const std::string json = BuildPlanJson(options, route, graph, update, update_elapsed,
                                           elapsed, source);
    std::cout << json << '\n';
    if (!options.json_path.empty()) {
        std::ofstream output(options.json_path);
        if (!output) throw std::runtime_error("cannot write " + options.json_path);
        output << json << '\n';
    }
    return route.success ? 0 : 3;
}
}  // namespace
int main(int argc, char** argv) {
    if (argc > 1 && (std::string(argv[1]) == "--far-map" ||
                     std::string(argv[1]) == "--vista-map")) {
        try {
            return ReplayFromLidarMap(argc, argv);
        } catch (const std::exception& error) {
            std::cerr << "FAR lidar replay failed: " << error.what() << '\n';
            return 2;
        }
    }
    int failures=0;
    for(const auto& test:std::vector<std::pair<const char*,std::function<void()>>>{
        {"native_snapshot",NativeSnapshotOwnership},{"native_metrics",NativePlannerMetrics},
        {"native_global_interface",GlobalPlannerContractAndSharing},
        {"native_door_epoch",DoorFallbackAndOldEpoch},
        {"native_goal_adjustment",GoalAdjustmentAndFreeNav},
        {"native_plugin_factory",NativePluginFactory},
        {"native_locked_read",LockedNativeRead},
        {"native_reentrant_callbacks",ReentrantCallbacksAndConfigurationChange}}) {
        try {test.second();std::cout<<"PASS "<<test.first<<'\n';}
        catch(const std::exception& error){++failures;std::cerr<<"FAIL "<<test.first<<": "<<error.what()<<'\n';}
    }
    return failures?1:0;
}
