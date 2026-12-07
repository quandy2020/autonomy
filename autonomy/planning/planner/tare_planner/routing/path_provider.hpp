/* Copyright 2026 The Openbot Authors. */
/**
 * @file path_provider.hpp
 * @brief Consume one planner-owned graph for route costs and completion provenance.
 */
#pragma once
#include "autonomy/planning/planner/tare_planner/map_types.hpp"
#include "autonomy/planning/planner/far_planner/route_planner.hpp"
namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
/**
 * @brief Evidence copied from the actual graph owner, never invented by exploration.
 */
using RouteMapEvidence = planning::planner::far_planner::FarMapEvidence;
/**
 * @brief Read-only route interface; task strategies never own a competing Vista graph.
 */
class PathProvider {
public:
    virtual ~PathProvider()=default;
    /**
     * @brief Return actual route evidence; absence cannot satisfy completion.
     */
    virtual std::optional<RouteMapEvidence> Evidence() const { return {}; }
    /**
     * @brief Query a route to an observation pose using the existing planner owner.
     */
    virtual planning::planner::far_planner::FarRoute Route(const Pose2d& start,const Pose2d& goal) const=0;
    /**
     * @brief Allow cancellation-aware providers without inventing a successful route.
     */
    virtual planning::planner::far_planner::FarRoute Route(const Pose2d& start,const Pose2d& goal,
        const std::function<bool()>& canceled) const {
        if(canceled && canceled()) {
            planning::planner::far_planner::FarRoute result;result.canceled=true;return result;
        }
        return Route(start,goal);
    }
    /**
     * @brief Return route length in meters, or infinity when no route is available.
     */
    double Distance(const Pose2d& start,const Pose2d& goal) const {
        auto route=Route(start,goal);return route.success?route.length:std::numeric_limits<double>::infinity();
    }
};
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
