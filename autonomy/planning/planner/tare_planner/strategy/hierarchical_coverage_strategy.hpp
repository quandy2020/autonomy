/* Copyright 2026 The Openbot Authors. */
/**
 * @file hierarchical_coverage_strategy.hpp
 * @brief Global region ordering and resumable local/fair coverage enumeration.
 */
#pragma once

#include <set>

#include "autonomy/planning/planner/tare_planner/frontier/frontier_queue.hpp"
#include "autonomy/planning/planner/tare_planner/strategy/exploration_strategy.hpp"
#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint_sampler.hpp"

#include "autonomy/planning/planner/tare_planner/strategy/hierarchical_coverage_options.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Keeps sweep evidence separate from monotonic measured-quality
 * changes.
 */
class HierarchicalCoverageStrategy final : public ExplorationStrategy
{
public:
    /**
     * @brief Constructs a strategy using shared real route and visibility
     * providers.
     */
    HierarchicalCoverageStrategy(
        std::shared_ptr<const PathProvider> paths,
        std::shared_ptr<const ViewpointEvaluator> evaluator,
        HierarchicalCoverageOptions options = {});
    /**
     * @brief Clears session history, cursors and completed sweep proofs.
     */
    void Reset() override;
    /**
     * @brief Update relocation momentum from one exact localization sample.
     */
    void UpdateMeasuredMotion(const Pose2d& pose, double acquisition_stamp,
                              const MomentumSampleIdentity& identity) override;
    /**
     * @brief Selects an intent or reports progress of the finite candidate
     * sweep.
     */
    StrategyDecision Select(
        const Pose2d&, const Pose2d&, const MapReadView&, const CoverageState&,
        perception::SensorMask, double now,
        const std::function<bool()>& cancel_checker = {}) override;
    /**
     * @brief Exclude a failed viewpoint neighbourhood from the next
     * selections.
     */
    void MarkFailed(const ObservationGoal&, double now) override;
    /**
     * @brief Returns the strategy-owned fair revisit queue.
     */
    FrontierQueue& frontier_queue() {
        return queue_;
    }
    /**
     * @brief Returns the strategy-owned immutable measured 3-D snapshot.
     *
     * The returned view owns only frozen geometry evidence; callers cannot
     * update, clear, or otherwise become another rolling-field owner.
     */
    std::shared_ptr<const RollingViewpointFieldView> RollingFieldView()
        const noexcept {
        return rolling_field_ ? rolling_field_->Read() : nullptr;
    }

private:
    // Route owner used for travel costs.
    std::shared_ptr<const PathProvider>
        paths_;

    // Actual sensor visibility models.
    std::shared_ptr<const ViewpointEvaluator>
        evaluator_;

    // Frozen strategy configuration.
    HierarchicalCoverageOptions options_;

    // Acquisition-motion hysteresis, when enabled.
    std::optional<MomentumTracker>
        momentum_tracker_;

    // Relocation-only ordering hint.
    MomentumState momentum_state_;

    // Geometry-only measured 3-D clearance owner.
    std::unique_ptr<RollingViewpointField>
        rolling_field_;

    // Sampling cursor dependency.
    std::uint64_t rolling_field_generation_ =
        0;

    // Stable global region assignments.
    RegionManager regions_;

    // Fair pending-work and retry ordering.
    FrontierQueue queue_;

    // Coordinate epoch of all sampling history.
    std::uint64_t epoch_ = 0;

    // Session-local monotonic observation intent identity.
    std::uint64_t next_goal_ =
        0;

    // Last accepted fair selection time.
    double last_fair_selection_ =
        -1e30;

    // Current enumeration geometry revision.
    std::uint64_t sampling_map_revision_ =
        0;

    // Current requirements revision.
    std::uint64_t sampling_coverage_revision_ =
        0;

    // Current executable sensor capabilities.
    perception::SensorMask sampling_sensors_ =
        0;

    // Next coarse candidate slot.
    std::size_t normal_cursor_ = 0;

    // Next exhaustive candidate slot.
    std::size_t sweep_cursor_ = 0;

    // Next global region representative batch.
    std::size_t region_cursor_ =
        0;

    // Gain-qualified regions seen.
    std::set<std::pair<int, int>>
        remote_admissible_regions_in_pass_;

    // Whether absence can update low-value hysteresis.
    bool remote_candidate_pass_compatible_ =
        true;

    // Sticky feasible remote relocation
    // target.
    std::optional<std::pair<int, int>>
        preferred_remote_region_;

    // A whole pass had compatible dependencies.
    bool sweep_completed_ =
        false;

    // Owner time when the last valid pass finished.
    double sweep_completed_at_ =
        0;

    // Geometry at the start of that pass.
    std::uint64_t sweep_start_map_revision_ =
        0;

    // Requirements at pass start.
    std::uint64_t sweep_start_coverage_revision_ =
        0;

    // Source capabilities at pass start.
    perception::SensorMask sweep_start_sensors_ =
        0;

    // Reachability origin dependency.
    std::optional<std::pair<int, int>>
        sampling_start_cell_;
    struct FailedViewpoint {
        // Candidate pose temporarily excluded after failure.
        Pose2d pose;

        // Expiration of the retry cooldown in session time.
        double until = 0;
    };

    // Bounded retry cooldown.
    std::vector<FailedViewpoint>
        failed_viewpoints_;

    // Still-compatible dense
    // views from prior pages.
    std::vector<Viewpoint> retained_local_views_;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
