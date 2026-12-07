/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 */

#include "autonomy/control/controller/policy_controller/sand_planner/diffusion_visualizer.hpp"

#include <algorithm>

#include <automsgs/msgs/std_msgs/color_rgba.pb.h>
#include <automsgs/msgs/visualization_msgs/marker.pb.h>

#include "autonomy/control/controller/policy_controller/sand_planner/native_spline_tracker.hpp"

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {
namespace sand_planner {
namespace {

using Marker = automsgs::msgs::visualization_msgs::Marker;

void SetColor(automsgs::msgs::std_msgs::ColorRGBA* color, float r, float g,
              float b, float a) {
    color->set_r(r);
    color->set_g(g);
    color->set_b(b);
    color->set_a(a);
}

}  // namespace

void DiffusionVisualizer::Configure(const std::string& plugin_name) {
    node_ = autolink::CreateNode(plugin_name + "_sand_viz");
    selected_pub_ = node_->CreateWriter<automsgs::msgs::nav_msgs::Path>(
        "/policy_controller/optimal_path");
    mppi_selected_pub_ = node_->CreateWriter<automsgs::msgs::nav_msgs::Path>(
        "/mppi_controller/optimal_path");
    candidates_pub_ =
        node_->CreateWriter<automsgs::msgs::visualization_msgs::MarkerArray>(
            "/policy_controller/candidate_trajectories");
    mppi_candidates_pub_ =
        node_->CreateWriter<automsgs::msgs::visualization_msgs::MarkerArray>(
            "/mppi_controller/candidate_trajectories");
}

void DiffusionVisualizer::Publish(
    const automsgs::msgs::geometry_msgs::PoseStamped& pose,
    const std::vector<Eigen::Vector3d>& selected,
    const std::vector<std::vector<Eigen::Vector3d>>& candidates,
    int waypoint_count) {
    if (!node_) {
        return;
    }
    const int samples = std::max(8, waypoint_count);
    automsgs::msgs::nav_msgs::Path selected_path;
    std::string error;
    if (selected.size() >= 4 &&
        BuildSandPlannerPath(selected, pose, samples, &selected_path, &error)) {
        if (selected_pub_) {
            selected_pub_->Write(selected_path);
        }
        if (mppi_selected_pub_) {
            mppi_selected_pub_->Write(selected_path);
        }
    }

    automsgs::msgs::visualization_msgs::MarkerArray array;
    int id = 0;
    const auto& frame = pose.header().frame_id().empty()
                            ? std::string("map")
                            : pose.header().frame_id();
    for (const auto& controls : candidates) {
        automsgs::msgs::nav_msgs::Path path;
        if (controls.size() < 4 ||
            !BuildSandPlannerPath(controls, pose, samples, &path, &error)) {
            continue;
        }
        auto* marker = array.add_markers();
        marker->mutable_header()->CopyFrom(pose.header());
        marker->mutable_header()->set_frame_id(frame);
        marker->set_ns("sand_diffusion");
        marker->set_id(id++);
        marker->set_type(Marker::LINE_STRIP);
        marker->set_action(Marker::ADD);
        marker->mutable_scale()->set_x(0.03);
        SetColor(marker->mutable_color(), 0.42f, 0.66f, 1.0f, 0.45f);
        for (const auto& pose_i : path.poses()) {
            auto* point = marker->add_points();
            point->set_x(pose_i.pose().position().x());
            point->set_y(pose_i.pose().position().y());
            point->set_z(pose_i.pose().position().z() + 0.04);
        }
    }
    if (id == 0) {
        auto* clear = array.add_markers();
        clear->mutable_header()->CopyFrom(pose.header());
        clear->set_ns("sand_diffusion");
        clear->set_id(0);
        clear->set_action(Marker::DELETEALL);
    }
    if (candidates_pub_) {
        candidates_pub_->Write(array);
    }
    if (mppi_candidates_pub_) {
        mppi_candidates_pub_->Write(array);
    }
}

}  // namespace sand_planner
}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy
