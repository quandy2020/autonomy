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
 * @file scheduler.cpp
 * @brief FAR algorithm scheduler: perception, contour, graph, and search.
 */

#include "autonomy/planning/planner/far_planner/scheduler/scheduler.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>

#include "autonomy/common/logging.hpp"
#include "autonomy/planning/planner/far_planner/common/cloud_convert.hpp"
#include "autonomy/transform/tf2/exceptions.h"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {
namespace {

Scheduler* g_active_scheduler = nullptr;

std::shared_ptr<autonomy::transform::Buffer> SharedTfBuffer() {
    auto* raw = autonomy::transform::Buffer::Instance();
    if (!raw) return nullptr;
    return std::shared_ptr<autonomy::transform::Buffer>(raw, [](autonomy::transform::Buffer*) {});
}

pcl::PointCloud<pcl::PointXYZI>::Ptr MakeCloud() {
    return pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
}

}  // namespace

Scheduler::Scheduler() = default;

Scheduler::~Scheduler() {
    std::lock_guard<std::recursive_mutex> lock(RuntimeMutex());
    if (g_active_scheduler == this) {
        runtime_.Capture();
        PlannerContext::Bind(nullptr);
        g_active_scheduler = nullptr;
    }
}

void Scheduler::EnterRuntime() const {
    RuntimeMutex().lock();
    if (g_active_scheduler != this) {
        if (g_active_scheduler != nullptr) {
            g_active_scheduler->runtime_.Capture();
        }
        runtime_.Restore();
        PlannerContext::Bind(&context_);
        g_active_scheduler = const_cast<Scheduler*>(this);
    }
    ++runtime_depth_;
}

void Scheduler::LeaveRuntime() const {
    if (runtime_depth_ > 0) --runtime_depth_;
    RuntimeMutex().unlock();
}

void Scheduler::ImportGraph(const automsgs::msgs::geometry_msgs::Graph& graph) {
    RuntimeGuard runtime(*this);
    graph_messenger_.ImportGraph(graph);
}

void Scheduler::Initialize(const SchedulerOptions& params) {
    RuntimeGuard runtime(*this);
    scheduler_options_ = params;
    LoadParameters();

    contour_detector_.Initialize(contour_detect_params_);
    dynamic_graph_.Initialize(graph_params_);
    graph_planner_.Initialize(graph_planner_params_);
    contour_graph_.Initialize(scheduler_options_.robot_diameter * 4.0f);
    visualizer_.Initialize();
    map_handler_.Initialize(map_params_);
    scan_handler_.Initialize(scan_params_);
    graph_messenger_.Initialize(graph_params_);

    odometry_node_ = nullptr;
    is_cloud_initialized_ = false;
    is_odometry_initialized_ = false;
    is_scan_initialized_ = false;
    is_planner_running_ = false;
    is_graph_initialized_ = false;
    is_reset_environment_ = false;
    is_stop_update_ = false;
    is_initialized_ = false;

    new_vertices_ = MakeCloud();
    temporary_obstacle_cloud_ = MakeCloud();
    temporary_free_cloud_ = MakeCloud();
    temporary_cloud_ = MakeCloud();
    scan_grid_cloud_ = MakeCloud();
    local_terrain_cloud_ = MakeCloud();
    terrain_height_cloud_ = MakeCloud();
    viewpoint_around_cloud_ = MakeCloud();
    viewpoint_obstacle_tree_ =
        pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr(new pcl::KdTreeFLANN<pcl::PointXYZI>());

    PlannerContext::Active().new_cloud_kd_tree_->setSortedResults(false);
    PlannerContext::Active().filter_cloud_kd_tree_->setSortedResults(false);
    viewpoint_obstacle_tree_->setSortedResults(false);

    PlannerContext::Active().stacked_new_cloud_->clear();
    PlannerContext::Active().stacked_dynamic_obstacle_cloud_->clear();

    ClearTemporaryMemory();
    PlannerContext::Active().robot_position = Point3D(0, 0, 0);
    PlannerContext::Active().free_odometry_position = Point3D(0, 0, 0);

    robot_position_ = Point3D(0, 0, 0);
    navigation_heading_ = Point3D(0, 0, 0);
    robot_heading_ = Point3D(1, 0, 0);

    is_initialized_ = true;
    AINFO << "FAR Planner initialized.";
}

void Scheduler::ResetEnvironmentAndGraph() {
    RuntimeGuard runtime(*this);
    ResetInternalValues();
    dynamic_graph_.ResetCurrentGraph();
    map_handler_.ResetGridMapCloud();
    graph_planner_.Reset();
    contour_graph_.ResetCurrentContour();
    PlannerContext::Active().surround_obstacle_cloud_->clear();
    PlannerContext::Active().surround_free_cloud_->clear();
    PlannerContext::Active().stacked_new_cloud_->clear();
    PlannerContext::Active().stacked_dynamic_obstacle_cloud_->clear();
    PlannerContext::Active().current_new_cloud_->clear();
    PlannerContext::Active().current_dynamic_obstacle_cloud_->clear();
    local_boundary_.clear();
    visualizer_.VisualizePath({});
}

void Scheduler::UpdateGraph() {
    RuntimeGuard runtime(*this);
    if (!is_initialized_) return;
    if (is_reset_environment_) {
        ResetEnvironmentAndGraph();
        is_reset_environment_ = false;
        return;
    }
    if (!HasRequiredInputs()) return;

    dynamic_graph_.UpdateRobotPosition(robot_position_);
    odometry_node_ = dynamic_graph_.odometry_node();
    if (odometry_node_ == nullptr) {
        AWARN << "FAR: waiting for odometry.";
        return;
    }
    PlannerContext::Active().timer.StartTime("Total V-Graph Update");
    contour_detector_.BuildTerrainImageAndExtractContour(
        odometry_node_, PlannerContext::Active().surround_obstacle_cloud_, realworld_contour_);
    contour_graph_.UpdateContourGraph(odometry_node_, realworld_contour_);
    map_handler_.AdjustContourNodeHeight(ContourGraph::contour_graph);
    map_handler_.AdjustNodesHeight(navigation_graph_);
    dynamic_graph_.UpdateGlobalNearNodes();
    near_navigation_graph_ = dynamic_graph_.extended_match_nodes();
    contour_graph_.MatchContourWithNavigationGraph(navigation_graph_, near_navigation_graph_,
                                                   new_contour_nodes_);
    if (scheduler_options_.is_visual_opencv) {
        CloudOperations::ConvertContourNodeStackToPointCloud(new_contour_nodes_, new_vertices_);
        cv::Mat cloud_image = contour_detector_.cloud_image();
        contour_detector_.ShowCornerImage(cloud_image, new_vertices_);
    }
    new_nodes_.clear();
    if (!is_stop_update_ && dynamic_graph_.ExtractGraphNodes(new_contour_nodes_)) {
        new_nodes_ = dynamic_graph_.new_nodes();
    }
    dynamic_graph_.UpdateNavigationGraph(new_nodes_, is_stop_update_, clear_nodes_);

    PlannerContext::Active().timer.EndTime("Total V-Graph Update", is_graph_initialized_);

    navigation_graph_ = dynamic_graph_.navigation_graph();
    contour_graph_.ExtractGlobalContours();
    graph_planner_.UpdateVisibilityGraph(navigation_graph_);
    graph_planner_.UpdateGraphTraversability(odometry_node_, nullptr);
    graph_messenger_.UpdateGlobalGraph(navigation_graph_);

    HandleLocalBoundary(ContourGraph::local_boundary);

    const NavigationNode::SharedPtr last_navigation_point = dynamic_graph_.last_navigation_node();
    if (last_navigation_point != nullptr) {
        visualizer_.VisualizePoint(last_navigation_point->position, "last_nav_node",
                                   VizColor::kMagenta, 1.0f);
    }
    visualizer_.VisualizeNodes(clear_nodes_, "clear_nodes", VizColor::kOrange);
    visualizer_.VisualizeNodes(dynamic_graph_.out_of_range_contour_nodes(), "out_contour",
                               VizColor::kYellow);
    visualizer_.VisualizePoint(PlannerContext::Active().free_odometry_position, "free_odom_position",
                               VizColor::kOrange, 1.0f);
    visualizer_.VisualizeGraph(navigation_graph_);
    visualizer_.VisualizeContourGraph(ContourGraph::contour_graph);
    visualizer_.VisualizeGlobalPolygons(ContourGraph::global_contour,
                                        ContourGraph::unmatched_contour);
    visualizer_.PublishVisualization();

    if (!is_graph_initialized_ && !navigation_graph_.empty()) {
        is_graph_initialized_ = true;
    }
}

bool Scheduler::Plan(std::vector<NavigationNode::SharedPtr>& global_path, bool& is_reach_goal,
                     bool& is_free_nav, bool& is_planning_fails, Point3D& current_free_goal) {
    RuntimeGuard runtime(*this);
    global_path.clear();
    is_reach_goal = false;
    is_free_nav = false;
    is_planning_fails = false;
    current_free_goal = Point3D(0, 0, 0);
    if (!is_initialized_ || !is_graph_initialized_) return false;
    const NavigationNode::SharedPtr goal_node = graph_planner_.goal_node();
    if (goal_node == nullptr) {
        graph_planner_.UpdateGraphTraversability(odometry_node_, nullptr);
        return false;
    }
    const Point3D origin_goal = graph_planner_.OriginGoalPosition(true);
    auto goal_obstacle = MakeCloud();
    auto goal_free = MakeCloud();
    map_handler_.GetCloudOfPoint(origin_goal, goal_obstacle, CloudType::kObstacleCloud, true);
    map_handler_.GetCloudOfPoint(origin_goal, goal_free, CloudType::kFreeCloud, true);
    graph_planner_.UpdateFreeTerrainGrid(origin_goal, goal_obstacle, goal_free);
    graph_planner_.ReevaluateGoalPosition(goal_node, !scheduler_options_.is_multi_layer);

    PlannerContext::Active().timer.StartTime("Adding Goal to V-Graph");
    graph_planner_.UpdateGoalConnections(goal_node);
    graph_planner_.UpdateVisibilityGraph(dynamic_graph_.navigation_graph());
    PlannerContext::Active().timer.EndTime("Adding Goal to V-Graph");

    PlannerContext::Active().timer.StartTime("Path Search");
    graph_planner_.UpdateGraphTraversability(odometry_node_, goal_node);

    NavigationNode::SharedPtr last_navigation_node = navigation_node_;
    if (graph_planner_.PlanPathToGoal(goal_node, global_path, navigation_node_, current_free_goal,
                                      is_planning_fails, is_reach_goal, is_free_nav) &&
        navigation_node_ != nullptr) {
        Point3D waypoint = navigation_node_->position;
        if (navigation_node_ != goal_node) {
            waypoint = ProjectNavigationWaypoint(navigation_node_, last_navigation_node);
        } else if (scheduler_options_.is_viewpoint_extend) {
            visualizer_.VisualizeViewpointExtend(goal_node, goal_node->position);
        }
        is_planner_running_ = true;
        visualizer_.VisualizePoint(waypoint, "waypoint", VizColor::kMagenta, 1.5f);
        visualizer_.VisualizePoint(current_free_goal, "free_goal", VizColor::kGreen, 1.5f);
        visualizer_.VisualizePath(global_path, is_free_nav);
        PlannerContext::Active().timer.EndTime("Path Search");
        return !global_path.empty();
    }
    if (is_planner_running_) {
        global_path.clear();
        visualizer_.VisualizePath(global_path);
        is_planner_running_ = false;
        navigation_heading_ = Point3D(0, 0, 0);
    }
    PlannerContext::Active().timer.EndTime("Path Search");
    return false;
}

void Scheduler::HandleLocalBoundary(
    const std::vector<std::pair<Point3D, Point3D>>& local_boundary) {
    local_boundary_.clear();
    if (!scheduler_options_.is_pub_boundary || local_boundary.empty()) return;
    for (const auto& edge : local_boundary) {
        if (Geometry::DistanceToPlanarLineSegment(robot_position_, edge) >
            scheduler_options_.local_planner_range) {
            continue;
        }
        local_boundary_.push_back(edge);
    }
    Geometry::SortEdgesClockwise(robot_position_, local_boundary_);
}

Point3D Scheduler::ProjectNavigationWaypoint(
    const NavigationNode::SharedPtr& navigation_node,
    const NavigationNode::SharedPtr& last_navigation_node) {
    bool is_momentum = false;
    if (last_navigation_node == navigation_node ||
        (last_navigation_node != nullptr &&
         (last_navigation_node->position - navigation_node_->position).Norm() <
             PlannerContext::Active().near_distance)) {
        is_momentum = true;
    }
    Point3D waypoint = navigation_node->position;
    float free_distance = scheduler_options_.local_planner_range;
    const Point3D extend_point = ExtendViewpointOnObstacleCloud(
        navigation_node_, PlannerContext::Active().surround_obstacle_cloud_, free_distance);
    free_distance = std::max(free_distance, scheduler_options_.robot_diameter * 2.5f);
    if (scheduler_options_.is_viewpoint_extend) {
        waypoint = extend_point;
        visualizer_.VisualizeViewpointExtend(navigation_node_, waypoint);
    }
    const Point3D difference = waypoint - robot_position_;
    Point3D new_heading;
    if (is_momentum && navigation_heading_.Norm() > PlannerContext::Active().kEpsilon) {
        const float half_distance = free_distance / 2.0f;
        const float ratio = std::min(half_distance, difference.Norm()) / half_distance;
        new_heading = difference.Normalize() * ratio + navigation_heading_ * (1.0f - ratio);
    } else {
        new_heading = difference.Normalize();
    }
    if (navigation_heading_.Norm() > PlannerContext::Active().kEpsilon &&
        new_heading.NormalizedDot(navigation_heading_) < 0.0f) {
        Point3D temporary_heading(navigation_heading_.y(), -navigation_heading_.x(),
                                  navigation_heading_.z());
        if (temporary_heading.NormalizedDot(new_heading) < 0.0f) {
            temporary_heading.set_x(-temporary_heading.x());
            temporary_heading.set_y(-temporary_heading.y());
        }
        new_heading = temporary_heading;
    }
    navigation_heading_ = new_heading.Normalize();
    if (difference.Norm() < free_distance) {
        waypoint = waypoint + navigation_heading_ * (free_distance - difference.Norm());
    }
    return waypoint;
}

Point3D Scheduler::ExtendViewpointOnObstacleCloud(
    const NavigationNode::SharedPtr& navigation_node,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud, float& free_distance) {
    if (navigation_node->free_direction != NodeFreeDirection::CONVEX || obstacle_cloud->empty()) {
        return navigation_node->position;
    }
    CloudOperations::CropPointCloud(obstacle_cloud, viewpoint_around_cloud_,
                                    navigation_node->position,
                                    free_distance + PlannerContext::Active().near_distance);
    float max_radius =
        std::min((navigation_node->position - robot_position_).Norm(), free_distance) -
        PlannerContext::Active().near_distance;
    max_radius = std::max(max_radius, 0.0f);
    bool is_wall = false;
    const Point3D direction =
        -SurfaceDirection::SurfaceTopologyDirection(navigation_node->surface_directions, is_wall);
    if (!is_wall) {
        Point3D waypoint = navigation_node->position;
        if (viewpoint_around_cloud_->empty()) {
            waypoint = waypoint + direction * max_radius;
        } else {
            viewpoint_obstacle_tree_->setInputCloud(viewpoint_around_cloud_);
            const int neighbor_threshold = static_cast<int>(
                std::floor(PlannerContext::Active().near_distance / PlannerContext::Active().leaf_size));
            const float radius =
                PlannerContext::Active().near_distance / 2.0f + PlannerContext::Active().leaf_size;
            Point3D start = waypoint + direction * PlannerContext::Active().near_distance;
            float ray_distance = PlannerContext::Active().near_distance;
            bool is_occupied =
                static_cast<int>(CloudOperations::CountTreeNeighbors(
                    start, radius, viewpoint_obstacle_tree_)) > neighbor_threshold;
            waypoint = start;
            while (!is_occupied && ray_distance < free_distance) {
                start = start + direction * PlannerContext::Active().near_distance;
                ray_distance += PlannerContext::Active().near_distance;
                is_occupied = static_cast<int>(CloudOperations::CountTreeNeighbors(
                                  start, radius, viewpoint_obstacle_tree_)) > neighbor_threshold;
                if (ray_distance < max_radius) waypoint = start;
            }
            if (is_occupied) {
                waypoint = (navigation_node->position + waypoint -
                            direction * PlannerContext::Active().near_distance) /
                           2.0f;
                waypoint.set_z(navigation_node->position.z());
                free_distance = ray_distance - PlannerContext::Active().near_distance;
            }
            return waypoint;
        }
    }
    return navigation_node->position;
}

void Scheduler::SetWorldFrame(const std::string& world_frame) {
    if (world_frame.empty() || world_frame == scheduler_options_.world_frame) return;
    RuntimeGuard runtime(*this);
    scheduler_options_.world_frame = world_frame;
    PlannerContext::Active().world_frame_id = world_frame;
    graph_params_.Load(scheduler_options_);
}

void Scheduler::LoadParameters() {
    scheduler_options_.terrain_range =
        std::min(scheduler_options_.terrain_range, scheduler_options_.sensor_range);

    map_params_.Load(scheduler_options_);

    PlannerContext::Active().angle_noise = scheduler_options_.angle_noise_deg;
    PlannerContext::Active().accept_alignment = scheduler_options_.accept_align_deg;
    PlannerContext::Active().new_point_intensity_threshold = scheduler_options_.new_intensity_thred;
    PlannerContext::Active().navigation_clearance_distance = 0.5f;
    PlannerContext::Active().free_space_intensity = scheduler_options_.terrain_free_z;
    PlannerContext::Active().dynamic_obstacle_threshold = scheduler_options_.dyobs_update_thred;
    PlannerContext::Active().new_point_count = scheduler_options_.new_point_counter;
    PlannerContext::Active().obstacle_decay_time = scheduler_options_.dynamic_obs_decay_time;
    PlannerContext::Active().new_decay_time = scheduler_options_.new_points_decay_time;
    PlannerContext::Active().obstacle_inflate = scheduler_options_.obs_inflate_size;
    PlannerContext::Active().leaf_size = scheduler_options_.voxel_dim;
    PlannerContext::Active().near_distance = scheduler_options_.robot_diameter;
    PlannerContext::Active().height_voxel = map_params_.HeightVoxelDim();
    PlannerContext::Active().match_distance =
        scheduler_options_.robot_diameter * 2.0f + PlannerContext::Active().leaf_size;
    PlannerContext::Active().navigation_clearance_distance =
        scheduler_options_.robot_diameter / 2.0f + PlannerContext::Active().leaf_size;
    PlannerContext::Active().project_distance = scheduler_options_.voxel_dim;
    PlannerContext::Active().world_frame_id = scheduler_options_.world_frame;
    PlannerContext::Active().visualization_ratio = scheduler_options_.viz_ratio;
    PlannerContext::Active().height_tolerance =
        map_params_.FloorHeight() - PlannerContext::Active().height_voxel;
    PlannerContext::Active().cell_length = map_params_.CellLength();
    PlannerContext::Active().cell_height = map_params_.CellHeight();
    PlannerContext::Active().accept_alignment =
        PlannerContext::Active().accept_alignment / 180.0f * static_cast<float>(M_PI);
    PlannerContext::Active().angle_noise =
        PlannerContext::Active().angle_noise / 180.0f * static_cast<float>(M_PI);
    PlannerContext::Active().robot_diameter = scheduler_options_.robot_diameter;
    PlannerContext::Active().is_static_environment = scheduler_options_.is_static_env;
    PlannerContext::Active().is_debug = scheduler_options_.is_debug_output;
    PlannerContext::Active().is_multi_layer = scheduler_options_.is_multi_layer;
    PlannerContext::Active().vehicle_height = scheduler_options_.vehicle_height;
    PlannerContext::Active().sensor_range = scheduler_options_.sensor_range;
    PlannerContext::Active().margin_distance =
        scheduler_options_.sensor_range - PlannerContext::Active().match_distance;
    PlannerContext::Active().margin_height =
        PlannerContext::Active().height_tolerance - PlannerContext::Active().cell_height / 2.0f;
    PlannerContext::Active().terrain_range = scheduler_options_.terrain_range;
    PlannerContext::Active().local_plan_range = scheduler_options_.local_planner_range;

    graph_planner_params_.Load(scheduler_options_);
    graph_params_.Load(scheduler_options_);
    scan_params_.Load(scheduler_options_, map_params_.FloorHeight());

    contour_detect_params_.resize_ratio = scheduler_options_.contour_resize_ratio;
    contour_detect_params_.threshold_value = scheduler_options_.contour_filter_count;
    contour_detect_params_.is_save_image = false;
    contour_detect_params_.image_path = "";
    contour_detect_params_.blur_size = static_cast<int>(
        std::round(PlannerContext::Active().navigation_clearance_distance / scheduler_options_.voxel_dim));
    contour_detect_params_.sensor_range = scheduler_options_.sensor_range;
    contour_detect_params_.voxel_dimension = scheduler_options_.voxel_dim;
}

std::shared_ptr<autonomy::transform::Buffer> Scheduler::TfBuffer() const {
    return SharedTfBuffer();
}

void Scheduler::IngestOdom(const Point3D& robot_position, const Point3D& heading,
                           const std::string& frame_id) {
    RuntimeGuard runtime(*this);
    Point3D world_position = robot_position;
    Point3D world_heading = heading;
    if (!CloudOperations::IsSameFrameId(frame_id, scheduler_options_.world_frame)) {
        auto tf_buffer = TfBuffer();
        if (!tf_buffer) {
            AERROR << "Scheduler: odom TF buffer is null";
            return;
        }
        try {
            automsgs::msgs::builtin_interfaces::Time stamp;
            const auto tf = tf_buffer->lookupTransform(scheduler_options_.world_frame, frame_id, stamp,
                                                       1.0f);
            const auto& q = tf.transform().rotation();
            const auto& tr = tf.transform().translation();
            Eigen::Quaternionf rotation(static_cast<float>(q.w()), static_cast<float>(q.x()),
                                        static_cast<float>(q.y()), static_cast<float>(q.z()));
            Eigen::Vector3f translation(static_cast<float>(tr.x()), static_cast<float>(tr.y()),
                                        static_cast<float>(tr.z()));
            Eigen::Vector3f position =
                rotation * Eigen::Vector3f(world_position.x(), world_position.y(),
                                           world_position.z()) +
                translation;
            Eigen::Vector3f direction =
                rotation * Eigen::Vector3f(world_heading.x(), world_heading.y(), 0.f);
            world_position = Point3D(position.x(), position.y(), position.z());
            world_heading = Point3D(direction.x(), direction.y(), 0.f);
            if (world_heading.Norm() > PlannerContext::Active().kEpsilon) {
                world_heading = world_heading.Normalize();
            }
        } catch (const autonomy::transform::tf2::TransformException& ex) {
            AERROR << "Tracking odom TF lookup: " << ex.what();
            return;
        }
    }
    robot_position_ = world_position;
    PlannerContext::Active().robot_position = robot_position_;
    robot_heading_ = world_heading;
    if (!is_odometry_initialized_) {
        PlannerContext::Active().system_start_time = CloudConvert::NowSeconds();
        PlannerContext::Active().map_origin = robot_position_;
        map_handler_.UpdateRobotPosition(robot_position_);
    }
    is_odometry_initialized_ = true;
}

void Scheduler::ProcessCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& input_cloud,
                             const pcl::PointCloud<pcl::PointXYZI>::Ptr& output_cloud,
                             const std::string& frame_id) {
    output_cloud->clear();
    if (!input_cloud) return;
    *output_cloud = *input_cloud;
    if (output_cloud->empty()) return;
    CloudOperations::FilterCloud(output_cloud, scheduler_options_.voxel_dim);
    CloudOperations::RemoveNonFinitePoints(output_cloud);
    if (!CloudOperations::IsSameFrameId(frame_id, scheduler_options_.world_frame)) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "Scheduler: cloud frame does not match the world frame.";
        }
        auto tf_buffer = TfBuffer();
        if (!tf_buffer) {
            AERROR << "Scheduler: cloud TF buffer is null";
            return;
        }
        try {
            CloudOperations::TransformPointCloudFrame(frame_id, scheduler_options_.world_frame,
                                                      tf_buffer, output_cloud);
        } catch (const autonomy::transform::tf2::TransformException& ex) {
            AERROR << "Tracking cloud TF lookup: " << ex.what();
            return;
        }
    }
}

void Scheduler::IngestScanCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& scan_cloud,
                                const std::string& frame_id) {
    RuntimeGuard runtime(*this);
    if (scheduler_options_.is_static_env || !is_odometry_initialized_) return;
    ProcessCloud(scan_cloud, PlannerContext::Active().current_scan_cloud_, frame_id);
    scan_handler_.UpdateRobotPosition(robot_position_);
}

void Scheduler::IngestLocalTerrainCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                        const std::string& frame_id) {
    RuntimeGuard runtime(*this);
    if (scheduler_options_.is_static_env) return;
    ProcessCloud(cloud, local_terrain_cloud_, frame_id);
    CloudOperations::ExtractFreeAndObstacleCloud(local_terrain_cloud_,
                                                 PlannerContext::Active().local_terrain_free_,
                                                 PlannerContext::Active().local_terrain_obstacle_);
}

void Scheduler::IngestTerrainCloud(const pcl::PointCloud<pcl::PointXYZI>::Ptr& cloud,
                                   const std::string& frame_id) {
    RuntimeGuard runtime(*this);
    if (!is_odometry_initialized_) return;
    map_handler_.UpdateRobotPosition(PlannerContext::Active().robot_position);
    if (!is_stop_update_) {
        ProcessCloud(cloud, temporary_cloud_, frame_id);
        CloudOperations::CropBoxCloud(
            temporary_cloud_, robot_position_,
            Point3D(scheduler_options_.terrain_range, scheduler_options_.terrain_range,
                    PlannerContext::Active().height_tolerance));
        CloudOperations::ExtractFreeAndObstacleCloud(temporary_cloud_, temporary_free_cloud_,
                                                     temporary_obstacle_cloud_);
        if (!scheduler_options_.is_static_env) {
            CloudOperations::RemoveOverlapCloud(
                temporary_obstacle_cloud_, PlannerContext::Active().stacked_dynamic_obstacle_cloud_,
                true);
        }
        map_handler_.UpdateObstacleCloudGrid(temporary_obstacle_cloud_);
        map_handler_.UpdateFreeCloudGrid(temporary_free_cloud_);
        CloudOperations::ExtractNewObstaclePointCloud(
            temporary_obstacle_cloud_, PlannerContext::Active().surround_obstacle_cloud_,
            PlannerContext::Active().current_new_cloud_);
    } else {
        temporary_cloud_->clear();
        PlannerContext::Active().current_new_cloud_->clear();
    }
    map_handler_.GetSurroundFreeCloud(PlannerContext::Active().surround_free_cloud_);
    map_handler_.UpdateTerrainHeightGrid(PlannerContext::Active().surround_free_cloud_,
                                         terrain_height_cloud_);
    map_handler_.GetSurroundObstacleCloud(PlannerContext::Active().surround_obstacle_cloud_);
    PlannerContext::Active().current_dynamic_obstacle_cloud_->clear();
    if (!scheduler_options_.is_static_env && !is_stop_update_) {
        ExtractDynamicObstaclesFromScan(PlannerContext::Active().current_scan_cloud_,
                                        PlannerContext::Active().surround_obstacle_cloud_,
                                        PlannerContext::Active().surround_free_cloud_,
                                        PlannerContext::Active().current_dynamic_obstacle_cloud_);
        if (static_cast<int>(PlannerContext::Active().current_dynamic_obstacle_cloud_->size()) >
            PlannerContext::Active().dynamic_obstacle_threshold) {
            CloudOperations::InflateCloud(PlannerContext::Active().current_dynamic_obstacle_cloud_,
                                          scheduler_options_.voxel_dim, 1, true);
            map_handler_.RemoveObstacleCloudFromGrid(
                PlannerContext::Active().current_dynamic_obstacle_cloud_);
            CloudOperations::RemoveOverlapCloud(
                PlannerContext::Active().surround_obstacle_cloud_,
                PlannerContext::Active().current_dynamic_obstacle_cloud_);
            CloudOperations::FilterCloud(PlannerContext::Active().current_dynamic_obstacle_cloud_,
                                         scheduler_options_.voxel_dim);
            *PlannerContext::Active().current_new_cloud_ +=
                *PlannerContext::Active().current_dynamic_obstacle_cloud_;
            CloudOperations::FilterCloud(PlannerContext::Active().current_new_cloud_,
                                         scheduler_options_.voxel_dim);
        }
        CloudOperations::StackCloudByTime(PlannerContext::Active().current_dynamic_obstacle_cloud_,
                                          PlannerContext::Active().stacked_dynamic_obstacle_cloud_,
                                          PlannerContext::Active().obstacle_decay_time);
    }

    CloudOperations::StackCloudByTime(PlannerContext::Active().current_new_cloud_,
                                      PlannerContext::Active().stacked_new_cloud_,
                                      PlannerContext::Active().new_decay_time);
    CloudOperations::UpdateKdTrees(PlannerContext::Active().stacked_new_cloud_);

    if (!PlannerContext::Active().surround_obstacle_cloud_->empty()) is_cloud_initialized_ = true;

    visualizer_.VisualizePointCloud(PlannerContext::Active().stacked_new_cloud_);
    visualizer_.VisualizePointCloud(PlannerContext::Active().current_dynamic_obstacle_cloud_);
    visualizer_.VisualizePointCloud(PlannerContext::Active().surround_free_cloud_);
    visualizer_.VisualizePointCloud(PlannerContext::Active().surround_obstacle_cloud_);
    visualizer_.VisualizePointCloud(terrain_height_cloud_);
    std::vector<Point3D> neighbor_centers, occupancy_centers;
    map_handler_.GetNeighborCellCenters(neighbor_centers);
    map_handler_.GetOccupancyCellCenters(occupancy_centers);
    visualizer_.VisualizeMapGrids(neighbor_centers, occupancy_centers, map_params_.CellLength(),
                                  map_params_.CellHeight());
    if (!scheduler_options_.is_static_env) {
        scan_handler_.ExtractGridCloud(scan_grid_cloud_, GridStatus::kRay);
        visualizer_.VisualizePointCloud(scan_grid_cloud_);
    }
}

void Scheduler::ExtractDynamicObstaclesFromScan(
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& scan_cloud,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& obstacle_cloud,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& free_cloud,
    const pcl::PointCloud<pcl::PointXYZI>::Ptr& dynamic_obstacle_cloud) {
    scan_handler_.ReinitializeGrids();
    scan_handler_.SetCurrentScanCloud(scan_cloud, free_cloud);
    scan_handler_.ExtractDynamicObstacleCloud(obstacle_cloud, dynamic_obstacle_cloud);
}

void Scheduler::SetGoal(const Point3D& goal, const std::string& frame_id) {
    RuntimeGuard runtime(*this);
    if (!is_graph_initialized_) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "Scheduler: wait for the visibility graph before sending a goal.";
        }
        return;
    }
    Point3D world_goal = goal;
    if (!CloudOperations::IsSameFrameId(frame_id, scheduler_options_.world_frame)) {
        if (PlannerContext::Active().is_debug) {
            AWARN << "Scheduler: waypoint is not in the world frame.";
        }
        CloudOperations::TransformPointFrame(frame_id, scheduler_options_.world_frame, TfBuffer(),
                                             world_goal);
    }
    graph_planner_.UpdateGoal(world_goal);
    PlannerContext::Active().timer.StartTime("Overall_executing", true);
    visualizer_.VisualizePoint(world_goal, "original_goal", VizColor::kRed, 1.5f);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
