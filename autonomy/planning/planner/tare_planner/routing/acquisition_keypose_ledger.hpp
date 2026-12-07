/* Copyright 2026 The Openbot Authors. */
/**
 * @file acquisition_keypose_ledger.hpp
 * @brief Bounded edge-free ledger of exact acquisition-localized base poses.
 */
#pragma once

#include <array>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>

#include "autonomy/planning/planner/tare_planner/routing/acquisition_keypose.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Retains provenance-complete acquisition poses without route edges.
 * @details The owner serializes calls. Rejected or spacing-filtered evidence
 * never becomes a keypose. Source cursors still advance after a spacing filter
 * so stale packets cannot be admitted later. Vista remains the sole route-graph
 * owner.
 */
class AcquisitionKeyposeLedger
{
public:
    /**
     * @brief Construct a ledger with finite positive spacing and bounded
     * capacity.
     * @param[in] options Minimum measured spacing and maximum retained count.
     */
    explicit AcquisitionKeyposeLedger(
        AcquisitionKeyposeLedgerOptions options = {});

    /**
     * @brief Clear retained evidence and begin one explicit map epoch.
     * @param[in] epoch Coordinate-alignment identity for subsequent evidence.
     */
    void Reset(std::uint64_t epoch);

    /**
     * @brief Validate and conditionally retain one exact acquisition pose.
     * @param[in] evidence Exact localized pose and source packet identity.
     * @return Admission outcome, including spacing, epoch and provenance rejections.
     */
    AcquisitionKeyposeRecordResult Record(AcquisitionKeyposeEvidence evidence);

    /**
     * @return Explicit epoch accepted by this ledger, or zero while disabled.
     */
    std::uint64_t epoch() const {
    // Current localization and map alignment identity.
        return epoch_;
    }

    /**
     * @return Mutation generation for immutable snapshot publication.
     */
    std::uint64_t generation() const {
    // Mutation generation for snapshot readers.
        return generation_;
    }

    /**
     * @return Oldest-to-newest retained keyposes.
     */
    const std::deque<AcquisitionKeypose>& entries() const {
    // Retained keyposes ordered from oldest to newest.
        return entries_;
    }

private:
    struct SourceCursor {
        // Whether this source has established a cursor.
        bool initialized = false;

        // Latest admitted source packet ordinal.
        std::uint64_t sequence = 0;

        // Calibration identity of the latest admitted packet.
        std::uint64_t calibration_revision = 0;

        // Exact acquisition timestamp of the latest admitted packet.
        double stamp = 0;
    };

    /**
     * @brief Look up the independent ledger cursor for an observation source.
     * @param[in] sensor Sensor category of the evidence.
     * @return Source index, or an empty result for an unsupported sensor.
     */
    static std::optional<std::size_t> SourceIndex(
        perception::SensorKind sensor);

    // Spacing and retention limits for the session.
    AcquisitionKeyposeLedgerOptions options_;
    std::uint64_t epoch_ = 0;
    std::uint64_t generation_ = 0;

    // Next epoch-local keypose identity.
    std::uint64_t next_id_ = 0;

    // Latest admitted map geometry revision.
    std::uint64_t geometry_revision_ = 0;

    // World frame of the retained evidence.
    std::string frame_id_;

    // Independent input cursors for LiDAR and RGB-D.
    std::array<SourceCursor, 2> sources_{};
    std::deque<AcquisitionKeypose> entries_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
