/* Copyright 2026 The Openbot Authors. */
/**
 * @file momentum_sample_identity.hpp
 * @brief Provenance of one authoritative measured pose.
 */
#pragma once

#include <cstdint>
#include <string>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Identity accompanying one authoritative localization sample.
 */
struct MomentumSampleIdentity {
    // Identity of the exploration session.
    std::uint64_t session_id = 0;

    // Coordinate-alignment identity of the measured pose.
    std::uint64_t map_epoch = 0;

    // Localization owner generation of the pose.
    std::uint64_t localization_generation = 0;

    // Frame in which the sample is expressed.
    std::string frame_id;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
