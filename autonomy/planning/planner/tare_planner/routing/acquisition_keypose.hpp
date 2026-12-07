/* Copyright 2026 The Openbot Authors. */
/**
 * @file acquisition_keypose.hpp
 * @brief Provenance-complete acquisition keyposes without route-graph state.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "autonomy/common/navigation/grid_map.hpp"
#include "autonomy/common/observation/data/sensor_observation.hpp"

#include "autonomy/planning/planner/tare_planner/routing/acquisition_keypose_options.hpp"
#include "autonomy/planning/planner/tare_planner/routing/acquisition_keypose_evidence.hpp"
#include "autonomy/planning/planner/tare_planner/routing/keypose_record_result.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief One retained acquisition pose; it has no edges or route semantics.
 */
struct AcquisitionKeypose : AcquisitionKeyposeEvidence {
    // Epoch-scoped, strictly increasing ledger identity.
    std::uint64_t id =
        0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
