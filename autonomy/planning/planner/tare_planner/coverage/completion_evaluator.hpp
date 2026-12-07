/* Copyright 2026 The Openbot Authors. */
/**
 * @file completion_evaluator.hpp
 * @brief Evidence-based stable completion, including source-specific finite cuts.
 */
#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include "autonomy/common/observation/data/sensor_observation.hpp"

#include "autonomy/planning/planner/tare_planner/coverage/exploration_outcome.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/return_outcome.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/map_save_outcome.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/exploration_result.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/completion_evidence.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/completion_decision.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Confirm exploration completion across independent evidence rounds.
 */
class CompletionEvaluator {
public:
    /**
     * @brief Require a positive number of independent stable confirmation
     * rounds.
     * @param[in] required_rounds Number of accepted rounds required for
     *     completion.
     * @throws std::invalid_argument If required_rounds is zero.
     */
    explicit CompletionEvaluator(unsigned required_rounds = 3);
    /**
     * @brief Evaluate a finite evidence cut and update the confirmation streak.
     * @param[in] evidence Map, graph, observation and sweep evidence for this
     *     round.
     * @return Completion state, stable round count and diagnostic reason.
     */
    CompletionDecision Evaluate(const CompletionEvidence& evidence);
    /**
     * @brief Clear the evidence identity and confirmation streak.
     */
    void Reset();
private:
    // Minimum independent rounds for completion.
    unsigned required_rounds_;

    // Consecutive accepted rounds.
    unsigned stable_rounds_ = 0;

    // Alignment epoch bound to the current streak.
    std::optional<std::uint64_t> epoch_;

    // Geometry revision bound to the current streak.
    std::optional<std::uint64_t> revision_;

    // Last distinct confirmation round.
    std::optional<std::uint64_t> round_;

    // Last accepted per-source usable evidence prefix.
    std::optional<perception::ObservationCut> last_valid_cut_;

    // Last accepted legacy processed ordinal.
    std::optional<std::uint64_t> last_observation_watermark_;

    // Sensor sources bound to the current streak.
    perception::SensorMask last_required_sources_ = 0;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
