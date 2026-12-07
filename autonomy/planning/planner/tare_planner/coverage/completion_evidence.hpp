/* Copyright 2026 The Openbot Authors. */
/**
 * @file completion_evidence.hpp
 * @brief Source-specific evidence used to evaluate exploration completion.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Source-specific evidence used to evaluate exploration completion.
 */
struct CompletionEvidence {
    // Coordinate-alignment identity for this decision.
    std::uint64_t map_epoch = 0;

    // Active measured geometry revision.
    std::uint64_t geometry_revision = 0;

    // Legacy ordinal fused by the map owner.
    std::uint64_t map_watermark = 0;

    // Legacy ordinal incorporated by the graph owner.
    std::uint64_t graph_watermark = 0;

    // Legacy processed observation ordinal.
    std::uint64_t observation_watermark = 0;

    // Geometry revision checked by the finite sweep.
    std::uint64_t sweep_revision = 0;

    // Distinct confirmation attempt ordinal.
    std::uint64_t confirmation_round = 0;

    // Frontiers still reachable under current geometry.
    std::size_t reachable_frontiers = 0;

    // Coverage requirements still awaiting usable measurements.
    std::size_t pending_observations = 0;

    // Revisits still pending.
    std::size_t pending_revisits = 0;

    // Regions without a conclusive coverage decision.
    std::size_t unresolved_regions = 0;

    // Whether required sensing is healthy.
    bool sensing_healthy = false;

    // Whether required localization is healthy.
    bool localization_healthy = false;

    // True when the requested processing prefix is confirmed without loss.
    bool observation_queue_empty = false;

    // Whether fallback connectivity was independently checked.
    bool grid_fallback_checked = false;

    // Whether a compatible finite candidate sweep finished.
    bool sweep_checked = false;

    // Whether to require per-source prefixes instead of legacy watermarks.
    bool require_source_cuts = false;

    // Whether mapping attested the requested synchronization barrier.
    bool mapping_synchronized = false;

    // Source prefix fused by the map owner.
    perception::ObservationCut map_cut;

    // Source prefix incorporated by the graph owner.
    perception::ObservationCut graph_cut;

    // Fixed requested completion prefix.
    perception::ObservationCut observation_cut;

    // Prefix of measurements that passed observation validation.
    perception::ObservationCut valid_observation_cut;

    // Sources that must contribute new valid observations.
    perception::SensorMask required_observation_sources = 0;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
