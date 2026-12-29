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
 * @file odometry_adapter.hpp
 * @brief Autolink odometry ingress.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_ODOMETRY_ADAPTER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_ODOMETRY_ADAPTER_HPP_

#include <functional>
#include <memory>
#include <string>

#include <autolink/node/node.hpp>
#include <automsgs/msgs/nav_msgs/odometry.pb.h>

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::OdometryAdapter
 * @brief Stores the latest valid odometry sample and optionally subscribes.
 */
class OdometryAdapter {
public:
    /**
     * @brief Store an odometry sample as the latest pose.
     * @param[in] odom Incoming odometry message.
     */
    void Feed(const automsgs::msgs::nav_msgs::Odometry& odom);

    /**
     * @brief True after the first Feed() call.
     * @return true when Latest() holds a stored sample.
     */
    bool HasSample() const { return has_sample_; }

    /**
     * @brief Copy of the latest stored odometry sample.
     * @return Last sample passed to Feed().
     */
    automsgs::msgs::nav_msgs::Odometry Latest() const { return latest_; }

    /**
     * @brief Subscribe to an odometry channel.
     *
     * Samples with non-finite position or a near-zero quaternion are dropped.
     * A null node or empty channel is treated as success.
     * The node is owned by PlannerServer and only borrowed here.
     *
     * @param[in] node PlannerServer Autolink node, or null.
     * @param[in] channel Odometry channel name.
     * @param[in] ingest Callback invoked for each accepted sample.
     * @return false when a reader cannot be created or @p ingest is empty.
     */
    bool Start(std::shared_ptr<autolink::Node> node, const std::string& channel,
               const std::function<void(const automsgs::msgs::nav_msgs::Odometry&)>& ingest);

private:
    automsgs::msgs::nav_msgs::Odometry latest_;
    bool has_sample_ = false;
    std::shared_ptr<autolink::Node> node_;
    std::shared_ptr<void> reader_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_ODOMETRY_ADAPTER_HPP_
