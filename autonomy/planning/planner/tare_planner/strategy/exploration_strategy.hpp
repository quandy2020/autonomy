/* Copyright 2026 The Openbot Authors. */

/**
 * @file exploration_strategy.hpp
 * @brief Interface for measured exploration selection and progress.
 */
#pragma once
#include "autonomy/planning/planner/tare_planner/routing/momentum_tracker.hpp"
#include "autonomy/planning/planner/tare_planner/routing/visit_order_optimizer.hpp"

#include "autonomy/planning/planner/tare_planner/strategy/strategy_decision.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Define the worker-side contract for exploration decisions.
 */
class ExplorationStrategy
{
public:
    virtual ~ExplorationStrategy() = default;
    // Called on the strategy worker before the first job of every session.
    // Stateful implementations must clear cursors and selection/revisit
    // history.
    virtual void Reset() {}
    /**
     * @brief Admit one exact acquisition-localized pose for relocation-only
     * momentum ordering. Stateless strategies may ignore it.
     */
    virtual void UpdateMeasuredMotion(const Pose2d&, double,
                                      const MomentumSampleIdentity&) {}
    /**
     * @brief Choose the next executable observation intent or report search
     * progress.
     * @param[in] start Measured robot pose in the map frame.
     * @param[in] home Requested return pose in the map frame.
     * @param[in] map Immutable measured geometry snapshot.
     * @param[in] coverage Measured coverage and pending requirements.
     * @param[in] active Sensor sources currently available.
     * @param[in] now Current session time in seconds.
     * @param[in] cancel_checker Optional cooperative cancellation callback.
     * @return Local and global routes, the chosen intent and sweep status.
     */
    virtual StrategyDecision Select(
        const Pose2d& start, const Pose2d& home, const MapReadView& map,
        const CoverageState& coverage, perception::SensorMask active,
        double now, const std::function<bool()>& cancel_checker = {}) = 0;
    /**
     * @brief Suppress a repeatedly unreachable viewpoint for a bounded
     * cooldown.
     */
    virtual void MarkFailed(const ObservationGoal&, double) {}
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
