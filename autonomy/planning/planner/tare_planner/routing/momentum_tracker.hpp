/* Copyright 2026 The Openbot Authors. */
/**
 * @file momentum_tracker.hpp
 * @brief Measured-motion hysteresis for relocation ordering only.
 */
#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <Eigen/Core>

#include "autonomy/common/navigation/grid_map.hpp"

#include "autonomy/planning/planner/tare_planner/routing/momentum_tracker_options.hpp"
#include "autonomy/planning/planner/tare_planner/routing/momentum_sample_identity.hpp"
#include "autonomy/planning/planner/tare_planner/routing/momentum_state.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Tracks direction oscillation exclusively from measured robot motion.
 * @details This class cannot authorize routes, alter their cost, or certify
 * coverage. Consumers may use an active preferred direction only when ordering
 * otherwise-valid global relocation alternatives.
 */
class MomentumTracker
{
public:
    /**
     * @brief Construct with finite positive displacement sampling.
     * @param[in] options Measured displacement threshold and hysteresis counts.
     */
    explicit MomentumTracker(MomentumTrackerOptions options = {});

    /**
     * @brief Clear all measured-motion history and hysteresis state.
     */
    void Reset() noexcept;

    /**
     * @brief Admit one acquisition-localized robot pose.
     * @return Current state after processing or resetting on discontinuity.
     * @param[in] measured_pose Exact measured base pose.
     * @param[in] acquisition_stamp Time at which localization was acquired.
     * @param[in] identity Session, map and localization provenance.
     */
    MomentumState Update(const autonomy::navigation::Pose2d& measured_pose,
                         double acquisition_stamp,
                         const MomentumSampleIdentity& identity) noexcept;

    /**
     * @return Current measured-motion hysteresis state.
     */
    MomentumState state() const noexcept;

private:
    /**
     * @brief Check whether a localization sample continues the current sequence.
     * @param[in] identity Session, localization and coordinate identity.
     * @return True when the sample shares the stored motion provenance.
     */
    bool SameIdentity(const MomentumSampleIdentity& identity) const noexcept;

    // Frozen sampling and hysteresis thresholds.
    MomentumTrackerOptions options_;

    // Provenance bound to the current measured-motion sequence.
    std::optional<MomentumSampleIdentity> identity_;

    // Pose at the last displacement-qualified sample.
    std::optional<autonomy::navigation::Pose2d> sample_pose_;

    // Previous displacement direction in the map plane.
    std::optional<Eigen::Vector2d> movement_direction_;

    // Most recent accepted acquisition time.
    double latest_stamp_ = 0;

    // Whether the relocation bias is active.
    bool active_ = false;

    // Reversal evidence toward activation.
    unsigned reversal_count_ = 0;

    // Stable movement evidence toward release.
    unsigned stable_count_ = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
