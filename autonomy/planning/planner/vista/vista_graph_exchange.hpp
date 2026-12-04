/* Copyright 2026 The Openbot Authors. */
/**
 * @file vista_graph_exchange.hpp
 * @brief Native graph export and merge, replacing FAR graph_msger's role.
 * @details The wire format is the same `VISTAGRAPH 1` text the replay tool
 *          already emits. Importing merges vertices that land within a match
 *          distance, so a remote or previously saved graph can be fused into
 *          the live one without duplicating identities.
 */
#pragma once

#include <cstddef>
#include <string>

#include "autonomy/planning/planner/vista/visibility_graph.hpp"

namespace autonomy::planning::planner::vista {

/** @brief Counters of one import pass. */
struct GraphImportStats {
    std::size_t nodes_added = 0;  ///< Vertices created.
    std::size_t nodes_merged = 0;  ///< Vertices matched to an existing identity.
    std::size_t edges_added = 0;  ///< Chords inserted.
    std::size_t edges_skipped = 0;  ///< Chords dropped by validation.
};

/** @brief Serialize vertices and chords into the VISTAGRAPH text format. */
std::string ExportGraph(const VisibilityGraph& graph);

/**
 * @brief Parse and merge a VISTAGRAPH payload.
 * @param graph Destination graph; existing identities are preserved.
 * @param match_distance Maximum position distance for merging vertices, metres.
 * @throws std::invalid_argument The payload is malformed.
 */
GraphImportStats ImportGraph(const std::string& text, double match_distance,
                             VisibilityGraph* graph);

}  // namespace autonomy::planning::planner::vista
