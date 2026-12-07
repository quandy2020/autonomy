/* Copyright 2026 The Openbot Authors. */
/**
 * @file rolling_viewpoint_field.hpp
 * @brief Persistent rolling 3-D clearance evidence for sampled viewpoints.
 */
#pragma once

#include <Eigen/Core>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>

#include "autonomy/common/observation/data/observed_volume.hpp"
#include "autonomy/planning/planner/tare_planner/map_types.hpp"

#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_voxel_state.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_eligibility.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_update_status.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_options.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_update_result.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_field_query.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/rolling_viewpoint_view.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Bounded persistent 3-D field without route or lifecycle ownership.
 */
class RollingViewpointField final
{
public:
    /**
     * @brief Creates a field and validates its fixed allocation policy.
     * @throws std::invalid_argument If dimensions or work limits are invalid.
     * @param[in] options Fixed memory, bounds and rollover settings.
     */
    explicit RollingViewpointField(RollingViewpointFieldOptions options);

    RollingViewpointField(const RollingViewpointField&) = delete;
    RollingViewpointField& operator=(const RollingViewpointField&) = delete;

    /**
     * @brief Transactionally updates the field from a complete sparse volume.
     *
     * Invalid, stale, or canceled input never changes the published snapshot.
     * Callers may read concurrently; callers must not invoke Update and Clear
     * concurrently with each other.
     * @param[in] volume Synchronized sparse measured occupancy volume.
     * @param[in] focus_position World-frame position about which the window rolls.
     * @param[in] cancel_checker Optional cooperative cancellation callback.
     * @return Publication status and geometry-change diagnostics.
     */
    ViewpointFieldUpdateResult Update(
        const perception::ObservedVolumeView& volume,
        const Eigen::Vector3d& focus_position,
        const std::function<bool()>& cancel_checker = {});

    /**
     * @brief Returns the current immutable snapshot, or null before publication.
     */
    std::shared_ptr<const RollingViewpointFieldView> Read() const noexcept;

    /**
     * @brief Removes published geometry and advances the field generation.
     */
    void Clear() noexcept;

private:
    // Validated fixed geometry and memory limits.
    RollingViewpointFieldOptions options_;

    // Guards publication of immutable field state.
    mutable std::mutex mutex_;

    // Current field snapshot shared by readers.
    std::shared_ptr<const RollingViewpointFieldView> published_;

    // Monotonic geometry publication identity.
    std::uint64_t generation_ = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
