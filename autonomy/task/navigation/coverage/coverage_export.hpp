/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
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
 * @file coverage_export.hpp
 * @brief Coverage geometry, motion profiles and execution messages.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_EXPORT_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_EXPORT_HPP_

#include "autonomy/task/navigation/coverage/types.hpp"

namespace autonomy::task::coverage {

/**
 * @brief Reserves parallel state, pose, velocity and direction arrays for
 * appending.
 * @throws RequestException If a resulting size cannot fit a protobuf index.
 */
void ReservePathCapacity(ComputeAction::Result& output, int states, int poses);

/**
 * @brief Exports every path state as sampled poses with its direction.
 *
 * Conversion preserves the metric segment length, the vehicle heading, the
 * travel direction and the work semantics (swath versus turn), so a consumer
 * can rebuild the original path.
 *
 * @param[in] path Path to export.
 * @param[in] field Field providing the output reference point.
 * @param[in] frame Frame id written into every message header.
 * @param[in] cartesian Whether the output stays in the Cartesian frame.
 * @param[in] step Sample distance along each state, metres.
 * @param[in,out] output Result receiving appended poses, states and turn
 * metadata.
 * @throws RequestException Before writing if spacing or lengths are invalid or
 *         the state samples exceed one million, excluding the final stop pose.
 */
void ExportPath(const F2CPath& path, const F2CField& field,
                const std::string& frame, bool cartesian, double step,
                ComputeAction::Result& output);

/**
 * @brief Exports the coverage swaths in the requested coordinate frame.
 * @param[in] swaths Swaths to export.
 * @param[in] field Field providing the output reference point.
 * @param[in] frame Frame id written into every message header.
 * @param[in] cartesian Whether the output stays in the Cartesian frame.
 * @param[in] ordered Whether @p swaths already follow the route order.
 * @param[out] output Path components receiving the swath geometry.
 */
void ExportSwaths(const F2CSwaths& swaths, const F2CField& field,
                  const std::string& frame, bool cartesian, bool ordered,
                  proto::PathComponents& output);

/**
 * @brief Apply configured curvature limits and optional longitudinal passes.
 * @param[in,out] path Planned work or transfer states in execution order.
 * @param[in] config Validated paired acceleration and braking limits.
 */
void ApplyMotionLimits(F2CPath& path, const Configuration& config);

/// Append cleaned room outlines in the same coordinate frame as the region.
void AppendRegionPolygons(const F2CCells& cells, proto::CoverageRegion* region);

/**
 * @brief Orders grid regions and associates exported states with their regions.
 * @param[in] goal Grid dimensions and optional starting point.
 * @param[in] master Field supplying the output reference offset.
 * @param[in] field Local work polygons.
 * @param[in] swaths Local passes used to measure coverage.
 * @param[in] path Local path with one state per exported state.
 * @param[in,out] result Exported states and destination region records.
 */
void ExportGridRegions(const proto::CoverageRequest& goal,
                       const F2CField& master, const F2CCells& field,
                       const F2CSwaths& swaths, const F2CPath& path,
                       ComputeAction::Result& result);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_COVERAGE_EXPORT_HPP_
