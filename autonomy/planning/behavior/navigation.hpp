/*
 * Copyright 2025 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file navigation.hpp
 * @brief FollowPath adapter bridging ControllerServer and PomdpPlanner.
 */

#pragma once

#include <optional>
#include <string>

#include "automsgs/msgs/geometry_msgs/twist_stamped.pb.h"
#include "automsgs/msgs/nav_msgs/path.pb.h"
#include "autonomy/common/macros.hpp"
#include "autonomy/planning/behavior/model/grid.hpp"
#include "autonomy/planning/behavior/pomdp.hpp"
#include "autonomy/planning/behavior/visualizer.hpp"

namespace autonomy::planning::behavior {

/**
 * @class autonomy::planning::behavior::Navigation
 * @brief Produce bounded speed ceilings and local reference paths from the
 *        active global path and a fresh map/prediction snapshot.
 */
class Navigation final
{
public:
    AUTONOMY_SMART_PTR_DEFINITIONS(Navigation)

    using Path = automsgs::msgs::nav_msgs::Path;
    using Pose = automsgs::msgs::geometry_msgs::PoseStamped;
    using Velocity = automsgs::msgs::geometry_msgs::TwistStamped;
    using Map = automsgs::msgs::map_msgs::OccupancyGrid;

    /**
     * @brief Callback that populates predictions in @p request for the given
     *        robot @p pose and returns an immutable occupancy grid snapshot.
     */
    using Snapshot =
        std::function<std::shared_ptr<const Map>(const Pose&, Request&)>;

    /**
     * @brief Construct one adapter per controller instance.
     * @param[in] options Partial or full proto3 Options.
     * @param[in] snapshot Bounded, synchronous scene/map provider callback.
     */
    Navigation(Options options, Snapshot snapshot);

    /**
     * @brief Run one behavior-planning cycle and return the first-step speed
     *        ceiling.
     * @param[in] path Active global navigation path in the planning frame.
     * @param[in] pose Current robot pose in the same planning frame.
     * @param[in] velocity Measured robot twist with synchronized timestamp.
     * @return Non-negative speed ceiling (m/s), or std::nullopt on invalid
     *         input, infeasible plan, or braking decision.
     */
    std::optional<double> SpeedLimit(const Path& path, const Pose& pose,
                                     const Velocity& velocity);

    /**
     * @brief Inspect the most recent Decision from the same control thread.
     * @return Const reference to the last planning Decision.
     */
    const Decision& LastDecision() const;

    /**
     * @brief Export the highest-probability branch from @p decision as an
     *        automsgs nav_msgs::Path in @p frame_id (resampling C2 quintic
     *        corridor segments when present).
     * @param[in] decision Successful planning Decision.
     * @param[in] frame_id Target coordinate frame id.
     * @param[out] out Output local reference path (cleared on failure).
     * @param[in] samples_per_segment Sub-samples per quintic segment (>= 1).
     * @return True when @p decision succeeded and @p out was populated.
     */
    static bool ExportReferencePath(const Decision& decision,
                                    const std::string& frame_id, Path& out,
                                    int samples_per_segment = 4);

    /**
     * @brief Export the highest-probability branch from the last successful
     *        Decision as an automsgs nav_msgs::Path in the active planning
     *        frame.
     *
     * When a certified C2 quintic corridor spline is present, each segment is
     * uniformly resampled using @p samples_per_segment sub-intervals.
     * @param[out] out Output local reference path (cleared on failure).
     * @param[in] samples_per_segment Sub-samples per quintic segment (>= 1).
     * @return True when the last Decision succeeded and @p out was populated.
     */
    bool ReferencePath(Path& out, int samples_per_segment = 4) const;

    /**
     * @brief Number of consecutive cycles where planning was infeasible or
     *        selected emergency braking.
     * @return Non-negative consecutive blocked cycle count.
     */
    int ConsecutiveBlockedCycles() const;

    /**
     * @brief Callback invoked once when consecutive blocked cycles reach the
     *        configured global-replan threshold (re-armed upon recovery).
     */
    using ReplanCallback = std::function<void(int)>;

    /**
     * @brief Indicate whether persistent blockage warrants requesting a new
     *        global route from PlannerServer / BehaviorTree.
     * @param[in] threshold Minimum consecutive blocked cycles (>= 1).
     * @return True when ConsecutiveBlockedCycles() >= @p threshold.
     */
    bool NeedsGlobalReplan(int threshold = 5) const;

    /**
     * @brief Register an edge-triggered callback fired when persistent
     *        blockage reaches @p threshold consecutive cycles.
     * @param[in] callback Replan notification callback (empty disables).
     * @param[in] threshold Consecutive blocked cycle threshold (>= 1).
     */
    void SetReplanCallback(ReplanCallback callback, int threshold = 5);

    /**
     * @brief Build autoviz MarkerArray for the most recent Decision in the
     *        active planning frame.
     * @param[in] samples_per_segment Sub-samples per quintic segment (>= 1).
     * @return Populated MarkerArray (empty when last decision did not succeed).
     */
    BehaviorVisualizer::MarkerArray BuildMarkers(
        int samples_per_segment = 4) const;

private:
    static bool Target(const Path& path, const Point& robot, double lookahead,
                       Point& goal);

    Options options_;
    Snapshot snapshot_;
    PomdpPlanner planner_;
    detail::Grid grid_;
    Decision last_;
    std::string frame_;
    int blocked_cycles_ = 0;
    ReplanCallback replan_callback_;
    int replan_threshold_ = 5;
};

}  // namespace autonomy::planning::behavior
