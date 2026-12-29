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
 * @class autonomy::planning::planner::far_planner::PlannerVisualizer
 * @file planner_visualizer.hpp
 * @brief Publish the persistent FAR visibility graph for Autoviz.
 *
 * The visualizer is observation-only. It copies a completed graph snapshot and
 * never participates in route admission, collision checking, or motion safety.
 */
#ifndef AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_VISUALIZER_PLANNER_VISUALIZER_HPP_
#define AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_VISUALIZER_PLANNER_VISUALIZER_HPP_

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <autolink/node/node.hpp>
#include <automsgs/msgs/visualization_msgs/marker_array.pb.h>

#include "autonomy/planning/planner/far_planner/route_planner.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Converts one immutable FAR graph snapshot into native markers.
 */
class PlannerVisualizer {
 public:
  /**
   * @brief Create the graph marker channel.
   * @param[in] node Native Autolink node owned by the planner server.
   * @param[in] channel MarkerArray channel opened for a latest-value display.
   */
  PlannerVisualizer(std::shared_ptr<autolink::Node> node,
                       std::string channel);

  /**
   * @brief Publish graph topology and the last committed route.
   * @param[in] graph Immutable graph snapshot taken after an accepted update.
   * @param[in] route Last committed route, or empty before the first route.
   * @param[in] frame_id Coordinate frame shared by graph, route and map.
   * @return True when the native transport accepted the marker message.
   */
  bool Publish(const automsgs::msgs::geometry_msgs::Graph& graph,
               const automsgs::msgs::visualization_msgs::PolygonArray& polygons,
               const std::optional<FarRoute>& route,
               const std::string& frame_id);

  /**
   * @brief Publish a delete-all marker so stale graph markers disappear.
   * @return True if the native writer accepts the marker. False if the writer is unavailable or rejects it.
   */
  bool Clear();

  /**
   * @return Channel opened by this visualizer.
   */
  const std::string& channel() const { return channel_; }

 private:
  using Markers = automsgs::msgs::visualization_msgs::MarkerArray;

  // Autolink writer for the graph marker array.
  std::shared_ptr<autolink::Writer<Markers>> writer_;

  // Channel on which graph markers are published.
  std::string channel_;

  // Map geometry revision of the last published graph.
  std::uint64_t last_geometry_revision_ = 0;

  // Signature of the last published route.
  std::uint64_t last_route_signature_ = 0;

  // Monotonic timestamp used to rate-limit marker publishing.
  std::chrono::steady_clock::time_point last_publish_time_{};
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy

#endif  // AUTONOMY_PLANNING_PLANNER_FAR_PLANNER_VISUALIZER_PLANNER_VISUALIZER_HPP_
