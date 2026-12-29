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
 * @file boundary_publisher.hpp
 * @brief Autolink local navigation-boundary publisher.
 */

#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_BOUNDARY_PUBLISHER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_BOUNDARY_PUBLISHER_HPP_

#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <autolink/node/node.hpp>
#include <automsgs/msgs/geometry_msgs/polygon_stamped.pb.h>

#include "autonomy/planning/planner/far_planner/common/point.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @class autonomy::planning::planner::far_planner::BoundaryPublisher
 * @brief Publishes the local navigation boundary on an Autolink channel.
 *
 * Original FAR writes `/navigation_boundary` as `geometry_msgs/PolygonStamped`.
 * Each segment contributes two consecutive points. An empty boundary is ignored.
 */
class BoundaryPublisher {
public:
    /**
     * @brief Construct an idle publisher; Publish() is a no-op until a writer exists.
     */
    BoundaryPublisher() = default;

    /**
     * @brief Create a writer for the boundary channel.
     *
     * A null node or empty channel leaves Publish() as a no-op. Writer creation
     * failure also leaves the publisher idle; HasWriter() reports that case.
     * The node is owned by PlannerServer and only borrowed here.
     *
     * @param[in] node PlannerServer Autolink node, or null.
     * @param[in] channel Boundary channel name.
     */
    BoundaryPublisher(std::shared_ptr<autolink::Node> node, const std::string& channel);

    /**
     * @brief True when a writer was created for a non-empty channel.
     * @return true when Publish() can write to Autolink.
     */
    bool HasWriter() const { return writer_ != nullptr; }

    /**
     * @brief Publish local boundary segments as a stamped polygon.
     *
     * Empty boundaries are ignored so subscribers do not receive a reset
     * snapshot. Segment endpoints keep their planar coordinates; @p z is
     * written into every point.
     *
     * @param[in] boundary Local boundary segments in the world frame.
     * @param[in] frame_id Coordinate frame written into the header.
     * @param[in] z Height written into every polygon point.
     */
    void Publish(const std::vector<std::pair<Point3D, Point3D>>& boundary,
                 const std::string& frame_id, float z);

private:
    std::shared_ptr<autolink::Node> node_;
    std::shared_ptr<void> writer_;
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_PERCEPTION_BOUNDARY_PUBLISHER_HPP_
