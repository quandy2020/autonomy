/* Copyright 2026 The Openbot Authors. */
/**
 * @file frontier_queue.hpp
 * @brief Fair retry scheduling for measured frontier requirements only.
 */
#pragma once

#include <map>
#include <optional>

#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"

#include "autonomy/planning/planner/tare_planner/frontier/frontier_disposition.hpp"
#include "autonomy/planning/planner/tare_planner/frontier/frontier_record.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Maintains frontier fairness without duplicating coverage evidence.
 */
class FrontierQueue
{
public:
    /**
     * @brief Admit a frontier without resetting its pending age.
     * @param[in] id Stable requirement identity; other kinds are ignored.
     * @param[in] now Session time of initial admission.
     */
    void Upsert(const CoverageId& id, double now);
    /**
     * @brief Mirror measured completion for an admitted frontier.
     * @param[in] id Frontier identity.
     */
    void Confirm(const CoverageId& id);
    /**
     * @brief Defer a failed candidate and retain its first-pending age.
     * @param[in] id Frontier identity.
     * @param[in] now Session time of the failure.
     * @param[in] retry_after Retry delay in seconds.
     * @param[in] revision Geometry revision at the time of failure.
     * @param[in] reason Diagnostic explanation of the failure.
     */
    void Block(const CoverageId& id, double now, double retry_after,
               std::uint64_t revision, const std::string& reason);
    /**
     * @brief Record a route-owner rejection at one geometry revision.
     * @param[in] id Frontier identity.
     * @param[in] revision Geometry revision used by the route owner.
     * @param[in] proof Route-owner failure diagnostic.
     */
    void MarkUnreachable(const CoverageId& id, std::uint64_t revision,
                         const std::string& proof);
    /**
     * @brief Reopen failures when newer geometry may change reachability.
     * @param[in] revision Current geometry revision.
     */
    void ReopenForMapChange(std::uint64_t revision);
    /**
     * @brief Mirror the measured ledger’s frontier requirements and completion
     * state.
     * @param[in] coverage Authoritative requirement ledger.
     * @param[in] now Current session time in seconds.
     */
    void Synchronize(const CoverageState& coverage, double now);
    /**
     * @brief Find frontiers eligible for reconsideration.
     * @param[in] now Current session time in seconds.
     * @return Due frontier IDs in deterministic order.
     */
    std::vector<CoverageId> Due(double now) const;
    /**
     * @brief Choose the earliest pending frontier that is due.
     * @param[in] now Current session time in seconds.
     * @return The oldest due frontier or an empty result.
     */
    std::optional<CoverageId> OldestDue(double now) const;
    /**
     * @brief Count unconfirmed scheduled frontiers.
     * @return Number of records whose measured requirement remains open.
     */
    std::size_t PendingCount() const;
    /**
     * @brief Read the current scheduling metadata.
     * @return Records keyed by stable frontier identity.
     */
    const std::map<CoverageId, FrontierRecord>& records() const {
    // Retry metadata keyed by stable frontier identity.
        return records_;
    }
    /**
     * @brief Clear scheduling metadata on session or epoch reset.
     */
    void Reset() {
        records_.clear();
    }

private:
    std::map<CoverageId, FrontierRecord> records_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
