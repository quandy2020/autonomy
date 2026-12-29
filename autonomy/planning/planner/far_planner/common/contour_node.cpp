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
 * @file contour_node.cpp
 * @brief Contour vertex used by the FAR visibility graph (implementation).
 */

#include "autonomy/planning/planner/far_planner/common/contour_node.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

ContourNode::ContourNode()
    : is_global_match(false),
      is_contour_necessary(false),
      is_ground_associated(false),
      navigation_node_id(0),
      free_direction(NodeFreeDirection::UNKNOWN) {}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
