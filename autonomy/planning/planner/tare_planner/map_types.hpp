/* Copyright 2026 The Openbot Authors. */

/**
 * @file map_types.hpp
 * @brief Aliases for shared navigation and measured map contracts.
 */
#pragma once
#include "autonomy/common/observation/data/map_reader.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
// Task integration names refer to the shared, consumer-owned geometry contract.
// Planning depends on perception/data, never on task implementations or map writes.
using Pose2d = autonomy::navigation::Pose2d;
using Bounds2d = perception::Bounds2d;
using MapReadView = perception::MapReadView;
using MapReader = perception::MapReader;
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
