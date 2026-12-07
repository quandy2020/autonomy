/* Copyright 2026 The Openbot Authors. */
/**
 * @file map_save_outcome.hpp
 * @brief Map persistence outcomes.
 */
#pragma once

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Map persistence outcomes.
 */
enum class MapSaveOutcome {
    // The caller did not request this operation.
    kNotRequested,

    // The requested persistence operation succeeded.
    kSaved,

    // The requested persistence operation failed.
    kSaveFailed,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
