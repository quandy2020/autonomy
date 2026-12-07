/* Copyright 2026 The Openbot Authors. */
/**
 * @file frontier_window.hpp
 * @brief Robot-centered bounds of a three-dimensional frontier pass.
 */
#pragma once

#include <Eigen/Core>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Robot-centered extraction window for the upstream 3-D frontier pass.
 */
struct FrontierWindow {
    // Robot position in the measured volume's world frame.
    Eigen::Vector3d robot_position = Eigen::Vector3d::Zero();

    // X half-width of the local planning horizon in meters.
    double local_horizon_half_width_m = 0;

    // Sensor range in meters.
    double sensor_range_m = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
