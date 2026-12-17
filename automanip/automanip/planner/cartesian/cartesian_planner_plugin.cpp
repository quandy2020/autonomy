// Copyright 2026 The Openbot Authors
#include "autolink/plugin_manager/plugin_manager.hpp"
#include "automanip/planner/cartesian/cartesian_planner.hpp"

namespace automanip {
namespace planner {
AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(CartesianPlanner,
                                        common::PlannerInterface);
}  // namespace planner
}  // namespace automanip
