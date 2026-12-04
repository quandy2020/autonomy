/* Copyright 2026 The Openbot Authors. */
/**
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
#include "autonomy/planning/planner/vista/vista_constants.hpp"

namespace autonomy::planning::planner::vista {

using Pose2d = autonomy::navigation::Pose2d;

/** @brief Local corridor limits, mirroring FAR planner TerrainPlanner params. */
struct TerrainPlannerOptions {
    bool enabled = true;  ///< False keeps the planner planar even when heights exist.
    double voxel_size = 0.2;  ///< Corridor cell edge, metres.
    double corridor_radius = kDefaultTerrainRadius;  ///< Cylinder radius around the chord, metres.
    double local_range = 12.0;  ///< Half-width of the local window around the robot, metres.
    int inflate_cells = 1;  ///< Extra blockage around each measured terrain cell.
    std::size_t maximum_expansions = 65536;  ///< Bound on one corridor search.
};

/**
 * @brief Terrain occupancy sampled from one immutable map snapshot.
 * @details A cell is terrain-occupied when the route model marks it occupied,
 *          when its measured floor-to-ceiling gap cannot fit the platform, or
 *          when a measured voxel intersects the platform height band. The
 *          class never turns unknown cells into measured terrain.
 */
class TerrainPlanner {
public:
    /** @brief Validate corridor limits before any snapshot is admitted. */
    explicit TerrainPlanner(TerrainPlannerOptions options = {});

    /**
     * @brief Rebuild local terrain occupancy around the robot.
     * @param view Immutable map snapshot with optional height and volume evidence.
     * @param center Robot position selecting the local window.
     * @param safety Platform height and floor limits used for the occupancy test.
     * @details Planar views without height evidence keep an empty terrain layer,
     *          so a caller can distinguish unmeasured terrain from measured clear.
     */
    void Update(const perception::MapReadView& view, const Pose2d& center,
                const autonomy::navigation::SafetyOptions& safety);

    /** @brief Drop every local cell; the planner reports no terrain evidence. */
    void Clear();

    /** @return True when the last snapshot carried measured height or volume evidence. */
    bool HasEvidence() const { return has_evidence_; }

    /** @return True when no local terrain cell was built. */
    bool Empty() const { return cells_.empty(); }

    /** @return Number of coarse cells marked terrain-occupied. */
    std::size_t OccupiedCells() const { return occupied_cells_; }

    /** @brief Test one world point against the local terrain lattice. */
    bool IsPointOccupied(const Pose2d& point) const;

    /** @brief Measured floor-to-ceiling gap at one point; infinity when unknown. */
    double VerticalClearance(const Pose2d& point) const;

    /**
     * @brief FAR IsOnTerrainConnect equivalent.
     * @return True when a corridor-feasible path exists inside the connection cylinder.
     */
    bool SegmentFeasible(const Pose2d& from, const Pose2d& to) const;

    /**
     * @brief Cylinder-constrained A*, matching FAR TerrainPlanner::PlanPathFromPToP.
     * @param[out] path Simplified world path through corridor cells, start to end.
     * @return False when the corridor is blocked or outside the local window.
     */
    bool PlanPath(const Pose2d& from, const Pose2d& to, std::vector<Pose2d>* path) const;

private:
    struct Cell {
        bool occupied = false;  ///< Terrain blocks the platform height band.
        double floor = 0.0;  ///< Measured floor height, metres.
        double ceiling = std::numeric_limits<double>::infinity();  ///< Measured ceiling height.
    };

    TerrainPlannerOptions options_;  ///< Corridor limits retained for every update.
    bool has_evidence_ = false;  ///< Last snapshot actually carried 2.5D or 3D evidence.
    double origin_x_ = 0.0;  ///< Coarse lattice origin X, metres.
    double origin_y_ = 0.0;  ///< Coarse lattice origin Y, metres.
    double center_x_ = 0.0;  ///< Robot X of the accepted update, metres.
    double center_y_ = 0.0;  ///< Robot Y of the accepted update, metres.
    int width_ = 0;  ///< Coarse lattice width.
    int height_ = 0;  ///< Coarse lattice height.
    std::vector<Cell> cells_;  ///< Row-major local terrain lattice.
    std::size_t occupied_cells_ = 0;  ///< Terrain-occupied coarse cells.
};

}  // namespace autonomy::planning::planner::vista
