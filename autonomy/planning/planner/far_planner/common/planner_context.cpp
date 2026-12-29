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
 * @file planner_context.cpp
 * @brief Per-planner FAR thresholds, robot pose, and working clouds (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/planner_context.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

namespace {

/**
 * @brief Allocate an empty PCL cloud.
 * @return Shared pointer to a new PointXYZI cloud.
 */
pcl::PointCloud<pcl::PointXYZI>::Ptr MakeCloud() {
    return pcl::PointCloud<pcl::PointXYZI>::Ptr(new pcl::PointCloud<pcl::PointXYZI>());
}

/**
 * @brief Allocate a Kd-tree with unsorted neighbor results.
 * @return Shared pointer to a new KdTreeFLANN.
 */
pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr MakeTree() {
    pcl::KdTreeFLANN<pcl::PointXYZI>::Ptr tree(new pcl::KdTreeFLANN<pcl::PointXYZI>());
    tree->setSortedResults(false);
    return tree;
}

PlannerContext g_fallback_context;
PlannerContext* g_active_context = &g_fallback_context;

}  // namespace

PlannerContext::PlannerContext()
    : surround_obstacle_cloud_(MakeCloud()),
      surround_free_cloud_(MakeCloud()),
      stacked_new_cloud_(MakeCloud()),
      stacked_dynamic_obstacle_cloud_(MakeCloud()),
      current_new_cloud_(MakeCloud()),
      current_dynamic_obstacle_cloud_(MakeCloud()),
      current_scan_cloud_(MakeCloud()),
      local_terrain_obstacle_(MakeCloud()),
      local_terrain_free_(MakeCloud()),
      new_cloud_kd_tree_(MakeTree()),
      filter_cloud_kd_tree_(MakeTree()) {}

PlannerContext& PlannerContext::Active() {
    return *g_active_context;
}

void PlannerContext::Bind(PlannerContext* context) {
    g_active_context = context != nullptr ? context : &g_fallback_context;
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
