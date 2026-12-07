/* Copyright 2026 The Openbot Authors. */
/**
 * @file acquisition_keypose_evidence.hpp
 * @brief Common acquisition, calibration and localization evidence.
 */
#pragma once

#include <cstdint>
#include <string>
#include "autonomy/common/navigation/grid_map.hpp"
#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Exact admitted acquisition evidence before ledger identity
 * assignment.
 */
struct AcquisitionKeyposeEvidence {
    // Acquisition-localized base pose in frame_id.
    autonomy::navigation::Pose2d
        base_pose;

    // Source that produced the admitted measurement.
    perception::SensorKind source_sensor = perception::SensorKind::kLidar;

    // Nonzero ordinal of the source packet.
    std::uint64_t source_sequence =
        0;

    // Localization/map alignment identity.
    std::uint64_t map_epoch = 0;

    // Measured map geometry used when retaining the pose.
    std::uint64_t geometry_revision = 0;

    // Acquisition calibration identity.
    std::uint64_t calibration_revision =
        0;

    // Exact source acquisition time.
    double acquisition_stamp = 0;

    // World frame shared by pose and map evidence.
    std::string frame_id;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
