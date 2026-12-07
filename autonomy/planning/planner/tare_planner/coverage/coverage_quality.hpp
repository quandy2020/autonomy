/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_quality.hpp
 * @brief Shared validation and normalization for coverage quality.
 */
#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "autonomy/planning/planner/tare_planner/coverage/coverage_unit.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace coverage_quality {

/**
 * @brief Checks that a source has an explicitly supported ledger slot.
 */
inline bool SensorValid(perception::SensorKind sensor) {
    return sensor == perception::SensorKind::kLidar || sensor == perception::SensorKind::kRgbd;
}
/**
 * @brief Checks that a category has an explicitly supported reference scale.
 */
inline bool KindValid(CoverageKind kind) {
    return kind == CoverageKind::kFrontier || kind == CoverageKind::kSurface ||
           kind == CoverageKind::kDirection;
}
/**
 * @brief Validates raw quality without conflating it with completion.
 */
inline bool QualityValid(double quality) {
    return std::isfinite(quality) && quality >= 0 && quality <= 1;
}
/**
 * @brief Maps a previously validated source to its quality-array slot.
 */
inline std::size_t SensorIndex(perception::SensorKind sensor) {
    return sensor == perception::SensorKind::kLidar ? 0 : 1;
}
/**
 * @brief Normalizes raw quality to the task target, saturating at completion.
 */
inline double Completion(double quality, const CoverageUnit& unit) {
    return std::min(1.0, quality / unit.required_quality);
}

}  // namespace coverage_quality
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
