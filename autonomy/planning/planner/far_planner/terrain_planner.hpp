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
 * @class autonomy::planning::planner::far_planner::TerrainPlanner
 * @file terrain_planner.hpp
 * @brief FAR-style local terrain feasibility over measured 2.5D and 3D evidence.
 * @details The corridor search never certifies motion; it only rejects graph
 *          edges whose connecting cylinder contains terrain the route model
 *          cannot traverse. Execution safety remains with the command gate.
 */
#pragma once

#include <cstddef>
#include <limits>
#include <vector>

#include "autonomy/common/navigation/safety.hpp"
#include "autonomy/common/navigation/types.hpp"
#include "autonomy/common/observation/data/map_reader.hpp"
#include "autonomy/planning/planner/far_planner/far_planner_constants.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

using Pose2d = autonomy::navigation::Pose2d;

/**
 * @brief Local corridor limits, mirroring FAR planner TerrainPlanner params.
 */
struct TerrainPlannerOptions {
    // False keeps the planner planar even when heights exist.
    bool enabled = true;

    // Corridor cell edge, metres.
    double voxel_size = 0.2;

    // Cylinder radius around the chord, metres.
    double corridor_radius = kDefaultTerrainRadius;

    // Half-width of the local window around the robot, metres.
    double local_range = 12.0;

    // Extra blockage around each measured terrain cell.
    int inflate_cells = 1;

    // Bound on one corridor search.
    std::size_t maximum_expansions = 65536;
};

/**
 * @brief Terrain occupancy sampled from one immutable map snapshot.
 * @details A cell is terrain-occupied when the route model marks it occupied,
 *          when its measured floor-to-ceiling gap cannot fit the platform, or
 *          when a measured voxel intersects the platform height band. The
 *          class never turns unknown cells into measured terrain. */
class TerrainPlanner {
public:
    /**
     * @brief Construct a local terrain corridor checker.
     * @param[in] options Dimensions, search radius and sampling limits for the local lattice.
     */
    explicit TerrainPlanner(TerrainPlannerOptions options = {});

    /**
     * @brief Rebuild local terrain occupancy around the robot.
     * @param[in] view Immutable map snapshot with optional height and volume evidence.
     * @param[in] center Robot position selecting the local window.
     * @param[in] safety Platform height and floor limits used for the occupancy test.
     * @details Planar views without height evidence keep an empty terrain layer,
     *          so a caller can distinguish unmeasured terrain from measured clear.
     */
    void Update(const perception::MapReadView& view, const Pose2d& center,
                const autonomy::navigation::SafetyOptions& safety);

    /**
     * @brief Drop every local cell; the planner reports no terrain evidence.
     */
    void Clear();

    /**
     * @return True when the last snapshot carried measured height or volume evidence.
     */
    bool HasEvidence() const { return has_evidence_; }

    /**
     * @return True when no local terrain cell was built.
     */
    bool Empty() const { return cells_.empty(); }

    /**
     * @return Number of coarse cells marked terrain-occupied.
     */
    std::size_t OccupiedCells() const { return occupied_cells_; }

    /**
     * @brief Look up terrain occupancy at a world-space query point.
     * @param[in] point Query pose in the map frame.
     * @return True when the query falls on a marked terrain cell.
     */
    bool IsPointOccupied(const Pose2d& point) const;

    /**
     * @brief Read the measured floor-to-ceiling clearance at a point.
     * @param[in] point Query pose in the map frame.
     * @return Gap in metres, or positive infinity when unavailable.
     */
    double VerticalClearance(const Pose2d& point) const;

    /**
     * @brief Check whether a segment has a feasible local terrain connection.
     * @param[in] from First endpoint in the map frame.
     * @param[in] to Second endpoint in the map frame.
     * @return True when the chord or a corridor detour is allowed, or when terrain evidence is absent.
     */
    bool SegmentFeasible(const Pose2d& from, const Pose2d& to) const;

    /**
     * @brief Search the local grid inside the chord corridor.
     * @param[in] from Start pose in the map frame.
     * @param[in] to Goal pose in the map frame.
     * @param[out] path Optional output. Cleared first and filled with the accepted local path.
     * @return False when the corridor search fails. True without a path if terrain evidence is absent.
     */
    bool PlanPath(const Pose2d& from, const Pose2d& to, std::vector<Pose2d>* path) const;

private:
    struct Cell {
        // Terrain blocks the platform height band.
        bool occupied = false;

        // Measured floor height, metres.
        double floor = 0.0;

        // Measured ceiling height.
        double ceiling = std::numeric_limits<double>::infinity();
    };

    // Corridor limits retained for every update.
    TerrainPlannerOptions options_;

    // Last snapshot actually carried 2.5D or 3D evidence.
    bool has_evidence_ = false;

    // Coarse lattice origin X, metres.
    double origin_x_ = 0.0;

    // Coarse lattice origin Y, metres.
    double origin_y_ = 0.0;

    // Robot X of the accepted update, metres.
    double center_x_ = 0.0;

    // Robot Y of the accepted update, metres.
    double center_y_ = 0.0;

    // Coarse lattice width.
    int width_ = 0;

    // Coarse lattice height.
    int height_ = 0;

    // Row-major local terrain lattice.
    std::vector<Cell> cells_;

    // Terrain-occupied coarse cells.
    std::size_t occupied_cells_ = 0;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
