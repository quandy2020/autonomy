/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_id.hpp
 * @brief Stable identity of one observation requirement.
 */
#pragma once

#include <tuple>
#include "autonomy/planning/planner/tare_planner/coverage/coverage_kind.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Stable spatial/directional identity, independent of raw point density.
 */
struct CoverageId {
    // World-lattice X index.
    int x = 0;

    // World-lattice Y index.
    int y = 0;

    // World-lattice Z index.
    int z = 0;

    // Required viewing-direction bin.
    int direction = 0;

    // Observation category.
    CoverageKind kind = CoverageKind::kFrontier;
    /**
     * @brief Order coverage requirements by lattice coordinates, direction and
     * category.
     * @param[in] b Other coverage identity.
     * @return True if this identity sorts before the other identity.
     */
    bool operator<(const CoverageId& b) const {
        return std::tie(x,y,z,direction,kind) < std::tie(b.x,b.y,b.z,b.direction,b.kind);
    }
    /**
     * @brief Compare the stable keys of two coverage requirements.
     * @param[in] b Other coverage identity.
     * @return True if both identities describe the same requirement.
     */
    bool operator==(const CoverageId& b) const { return !(*this<b) && !(b<*this); }
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
