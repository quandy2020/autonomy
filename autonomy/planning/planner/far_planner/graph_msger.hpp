/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @class autonomy::planning::planner::far_planner::GraphMsger
 * @file graph_msger.hpp
 * @brief Native graph export and merge, replacing FAR graph_msger's role.
 * @details The wire format is the same `FARGRAPH 2` text the replay tool
 *          already emits. Importing merges vertices that land within a match
 *          distance, so a remote or previously saved graph can be fused into
 *          the live one without duplicating identities.
 */
#pragma once

#include <cstddef>
#include <string>

#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Counters of one import pass.
 */
struct GraphImportStats {
    // Vertices created.
    std::size_t nodes_added = 0;

    // Vertices matched to an existing identity.
    std::size_t nodes_merged = 0;

    // Chords inserted.
    std::size_t edges_added = 0;

    // Chords merged into an existing identity.
    std::size_t edges_merged = 0;

    // Chords dropped by validation.
    std::size_t edges_skipped = 0;
};

/**
 * @brief FAR GraphMsger: serialize and merge a visibility graph.
 */
class GraphMsger {
public:
    GraphMsger() = delete;

    /**
     * @brief Encode a visibility graph in the portable text format.
     * @param[in] graph Graph snapshot to serialize.
     * @return Serialized nodes and edges.
     */
    static std::string Export(const VisibilityGraph& graph);

    /**
     * @brief Merge a portable graph into a local graph.
     * @param[in] text Serialized graph in a supported format.
     * @param[in] match_distance Maximum distance for matching existing vertices, in metres.
     * @param[in,out] graph Destination graph that receives merged geometry.
     * @return Counts of imported and matched vertices and edges.
     */
    static GraphImportStats Import(const std::string& text, double match_distance,
                                   VisibilityGraph* graph);
};

/**
 * @brief Compatibility wrapper for GraphMsger::Export.
 */
inline std::string ExportGraph(const VisibilityGraph& graph) {
    return GraphMsger::Export(graph);
}

/**
 * @brief Compatibility wrapper for GraphMsger::Import.
 */
inline GraphImportStats ImportGraph(const std::string& text, double match_distance,
                                    VisibilityGraph* graph) {
    return GraphMsger::Import(text, match_distance, graph);
}

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
