/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_state.hpp
 * @brief Stable observation requirements and a ledger containing only measured evidence.
 */
#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <tuple>
#include <vector>
#include "autonomy/common/observation/data/sensor_observation.hpp"

#include "autonomy/planning/planner/tare_planner/coverage/coverage_kind.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/coverage_id.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/coverage_unit.hpp"
#include "autonomy/planning/planner/tare_planner/coverage/coverage_contribution.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Measured coverage owned by the exploration session's update thread.
 */
class CoverageState {
public:
    /**
     * @brief Clears requirements and evidence for a new alignment epoch.
     * @param[in] epoch New coordinate-alignment identity.
     */
    void Reset(std::uint64_t epoch);
    /**
     * @brief Updates a requirement without importing caller-supplied evidence.
     * @throws std::invalid_argument If identity, geometry or policy is invalid.
     * Measured evidence survives a policy change only when geometry is unchanged.
     * @param[in] unit Requirement geometry, identity and quality policy.
     */
    void Upsert(CoverageUnit unit);
    /**
     * @brief Applies measured quality from a valid source and nondecreasing time.
     * @return True only when source quality increases; invalid or old evidence returns false.
     * @param[in] id Requirement identity.
     * @param[in] sensor Source of the measured evidence.
     * @param[in] quality Raw quality in the interval (0, 1].
     * @param[in] stamp Acquisition time in seconds.
     */
    bool Confirm(const CoverageId& id, perception::SensorKind sensor, double quality, double stamp);
    /**
     * @brief Normalized quality residual, averaged over required sources.
     * @param[in] id Requirement identity.
     * @return Normalized quality still needed, or zero for absent or fulfilled work.
     */
    double Remaining(const CoverageId& id) const;
    /**
     * @brief Whether an existing requirement is fulfilled by measurements.
     * @param[in] id Requirement identity.
     * @return True for an existing requirement confirmed by measurements.
     */
    bool Complete(const CoverageId& id) const;
    /**
     * @brief Explicitly removes a requirement; window movement must not imply removal.
     * @param[in] id Identity of the requirement to remove.
     */
    void Remove(const CoverageId& id);
    /**
     * @brief Clears evidence after its geometry is invalidated.
     * @param[in] id Requirement whose evidence is no longer valid.
     */
    void Invalidate(const CoverageId& id);
    /**
     * @brief Reopens lost-source evidence while preserving other sources and policy.
     * Advances the work revision once, including an empty ledger, so a completed
     * sweep cannot conceal unknown-scope loss. Quality gains remain independent.
     * @throws std::invalid_argument If sources is empty or unsupported.
     * @param[in] sources Mask of sources whose measured evidence was lost.
     */
    void InvalidateSources(perception::SensorMask sources);
    /**
     * @brief Counts requirements awaiting measured quality evidence.
     * @return Number of requirements whose quality target is still unmet.
     */
    std::size_t PendingCount() const;
    /**
     * @brief Read view valid until the owner's next mutation.
     * @return Stable identities and measurement records.
     */
    const std::map<CoverageId, CoverageUnit>& units() const { return units_; }
    /**
     * @brief Alignment epoch of all requirements.
     * @return Alignment epoch of the ledger.
     */
    std::uint64_t epoch() const { return epoch_; }
    /**
     * @brief Revision of requirements and measured quality, excluding predictions.
     * @return Current revision including accepted measured quality gains.
     */
    std::uint64_t revision() const { return revision_; }
    /**
     * @brief Revision of the work domain, unchanged by monotonic quality gains.
     * Reset, changed/new requirements, removal and evidence invalidation advance
     * this revision. Consumers bind sweep proofs and intents to this value;
     * revision() remains available for measured-evidence diagnostics.
     * @return Revision covering changes to pending work and its geometry.
     */
    std::uint64_t requirements_revision() const { return requirements_revision_; }
private:
    // Current requirements and their actual measured evidence.
    std::map<CoverageId, CoverageUnit> units_;

    // Alignment epoch of all ledger geometry.
    std::uint64_t epoch_ = 0;

    // Monotonic revision of requirement and quality changes.
    std::uint64_t revision_ = 0;

    // Revision of the work domain excluding quality-only gains.
    std::uint64_t requirements_revision_ = 0;
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
