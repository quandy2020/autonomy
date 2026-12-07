/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/nav_msgs/path.pb.h>
#include <automsgs/msgs/visualization_msgs/marker_array.pb.h>

#include "autolink/autolink.hpp"

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {
namespace sand_planner {

/**
 * @brief Publish selected SanD spline and diffusion candidates for Autoviz.
 *
 * Selected Path: /policy_controller/optimal_path and /mppi_controller/optimal_path
 * (existing navigation.autoviz OptimalTrajectory display).
 * Candidates: MarkerArray LINE_STRIP on /policy_controller/candidate_trajectories
 * and /mppi_controller/candidate_trajectories.
 */
class DiffusionVisualizer {
public:
    void Configure(const std::string& plugin_name);
    void Publish(const automsgs::msgs::geometry_msgs::PoseStamped& pose,
                 const std::vector<Eigen::Vector3d>& selected,
                 const std::vector<std::vector<Eigen::Vector3d>>& candidates,
                 int waypoint_count);

private:
    std::shared_ptr<autolink::Node> node_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::nav_msgs::Path>>
        selected_pub_;
    std::shared_ptr<autolink::Writer<automsgs::msgs::nav_msgs::Path>>
        mppi_selected_pub_;
    std::shared_ptr<
        autolink::Writer<automsgs::msgs::visualization_msgs::MarkerArray>>
        candidates_pub_;
    std::shared_ptr<
        autolink::Writer<automsgs::msgs::visualization_msgs::MarkerArray>>
        mppi_candidates_pub_;
};

}  // namespace sand_planner
}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy
