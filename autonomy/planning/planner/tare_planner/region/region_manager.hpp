/* Copyright 2026 The Openbot Authors. */
/**
 * @file region_manager.hpp
 * @brief Stable regional scheduling metadata over measured coverage units.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <utility>
#include <vector>

#include "autonomy/planning/planner/tare_planner/viewpoint/viewpoint.hpp"

#include "autonomy/planning/planner/tare_planner/region/exploration_region_status.hpp"
#include "autonomy/planning/planner/tare_planner/region/exploration_region.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Maintains stable region records without owning completion or routes.
 */
class RegionManager
{
public:
    /**
     * @brief Construct square world-space bins of the requested side length.
     * @param[in] region_size Positive side length of a world region in meters.
     */
    explicit RegionManager(double region_size = 4.0);
    /**
     * @brief Refresh measured membership, preserving same-epoch history.
     *
     * Measured pending work reopens a region immediately. Two consecutive
     * empty refreshes close only its scheduling state; they do not complete
     * coverage or replace the strategy's exhaustive sweep proof.
     * @param[in] coverage Authoritative ledger providing measured region membership.
     */
    void Update(const CoverageState& coverage);
    /**
     * @brief Reopen remote scheduling on one admissible observed candidate.
     * @param[in] region Region whose remote representative is admissible.
     */
    void ObserveAdmissibleRemoteRegion(const std::pair<int, int>& region);
    /**
     * @brief Debounce low-value remote regions after one complete pass.
     *
     * Candidate predictions update coarse scheduling admission only; they never
     * change measured status, CoverageState, or completion evidence.
     * @param[in] admissible_regions Region identities with an executable remote viewpoint.
     */
    void CompleteRemoteCandidatePass(
        const std::set<std::pair<int, int>>& admissible_regions);
    /**
     * @brief Count only measured robot crossings into a different region.
     * @param[in] pose Measured base pose in the map frame.
     * @param[in] stamp Acquisition time in seconds.
     */
    void ObserveRobotPose(const Pose2d& pose, double stamp);
    /**
     * @brief Record the selected representative for scheduling continuity.
     * @param[in] region Lattice coordinates of the region.
     * @param[in] view_id Stable identity of the selected representative.
     */
    void SetRepresentative(const std::pair<int, int>& region,
                           std::uint64_t view_id);
    /**
     * @brief Return the floor-binned region containing a world pose.
     * @param[in] pose World-frame pose to assign.
     * @return Region coordinates in the square world lattice.
     */
    std::pair<int, int> RegionFor(const Pose2d& pose) const;
    
    /**
     * @brief Expose immutable region scheduling diagnostics.
     * @return Read-only region membership and scheduling state.
     */
    const std::map<std::pair<int, int>, ExplorationRegion>& regions() const {
        // Current region records keyed by lattice coordinates.
        return regions_;
    }

private:
    // Consecutive empty refreshes required to mark the region covered.
    static constexpr std::size_t kEmptyUpdatesToCovered = 2;

    // Consecutive low-value passes that suppress remote scheduling.
    static constexpr std::size_t kLowValuePassesToSuppressRemote = 2;

    // World-space side length of each square region in meters.
    double region_size_;

    // Alignment epoch of the region records.
    std::uint64_t epoch_ = 0;

    // Last region entered according to measured poses.
    std::optional<std::pair<int, int>> robot_region_;
    std::map<std::pair<int, int>, ExplorationRegion> regions_;
    std::map<std::pair<int, int>, std::map<CoverageId, std::size_t>>

    // Pending requirement indices grouped by region.
        pending_requirements_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
