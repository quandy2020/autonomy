/* Copyright 2026 The Openbot Authors. */
/**
 * @file viewpoint_field_update_status.hpp
 * @brief Publication outcome of a rolling field update.
 */
#pragma once

#include <cstdint>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Outcome of one transactional field update.
 */
enum class ViewpointFieldUpdateStatus : std::uint8_t {
    kPublished = 0,
    kUnchanged,
    kRejectedInvalid,
    kRejectedStale,
    kCanceled,
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
