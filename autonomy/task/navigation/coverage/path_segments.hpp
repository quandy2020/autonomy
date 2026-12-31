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
 * @file path_segments.hpp
 * @brief Split without deleting route geometry or direction transitions.
 */

#ifndef AUTONOMY_TASK_NAVIGATION_COVERAGE_PATH_SEGMENTS_HPP_
#define AUTONOMY_TASK_NAVIGATION_COVERAGE_PATH_SEGMENTS_HPP_

#include <optional>

#include "autonomy/task/navigation/coverage/coverage_server.hpp"
#include "autonomy/task/navigation/coverage/segment.hpp"
namespace autonomy::task::coverage {
/**
 * @brief Convert a matching planner response to bounded tool-off segments.
 * @param[in] path Planner response in the destination frame.
 * @param[in] target Requested endpoint, with a 0.10 metre position tolerance.
 * @param[in] max_poses Maximum poses per segment, including the shared boundary.
 * @param[in] canceled Optional stop predicate checked before each chunk.
 * @return Empty on cancellation or invalid geometry. Never returns a partial route.
 */
std::vector<Segment> BuildTransferSegments(
    const NavPath& path, const automsgs::msgs::geometry_msgs::PoseStamped& target,
    size_t max_poses, const CancelChecker& canceled = {});

/**
 * @brief Splits a planned result into bounded, exact geometry chunks.
 *
 * Splitting never drops a state and never reorders a segment: the concatenation
 * of the returned segments equals the planned path, so the follower sees the
 * same geometry the planner validated.
 *
 * @param[in] result Planned coverage result to split.
 * @param[in] max_poses Upper bound of poses per segment (2 to 500).
 * @param[in] allow_reverse Whether segments may drive backwards; when false a
 *            reverse segment is rejected instead of being flattened.
 * @param[in] merge_speed_segments Keep adjacent speed changes in one action
 *            using the minimum applicable cap. Explicit stops remain boundaries.
 * @return Segments in path order, each with its tool state and direction.
 * @throws CoverageException when a reverse segment is present and reverse
 *         driving is not allowed.
 */
std::vector<Segment> BuildSegments(const ComputeAction::Result& result,
                                   std::size_t max_poses, bool allow_reverse,
                                   bool merge_speed_segments = false);

/**
 * @brief Select a straight forward work prefix before a blocked sample.
 * @param[in] segment Original chunk, retained until prefix motion succeeds.
 * @param[in] blocked First blocked pose index in the full unsent chunk.
 * @param[in] clearance Minimum setback from the blocked sample in metres.
 * @return A prefix requiring fresh validation, or no usable approach.
 */
std::optional<Segment> ClearWorkPrefix(const Segment& segment, int blocked,
                                       double clearance);

/**
 * @brief Extract forward work beyond the last blocked pose, with setback.
 * @param[in] segment Unmodified original straight work segment.
 * @param[in] blocked Last blocked sample in the complete validation reply.
 * @param[in] clearance Required separation and minimum useful length in metres.
 * @return A candidate needing a separate tool-off transfer and revalidation.
 */
std::optional<Segment> ClearWorkSuffix(const Segment& segment, int blocked,
                                       double clearance);

/**
 * @brief Remove only a continuously observed prefix of a straight work strip.
 * @param[in,out] segment Forward work segment. Unchanged on insufficient evidence.
 * @param[in] trace Tool-on measurements in the same Cartesian frame.
 * @param[in] first_state First observation belonging to this dispatch.
 * @param[in] tolerance Maximum lateral error and overlap retained in metres.
 * @return Distance removed in metres. The final work pose is always retained.
 */
double TrimObservedPrefix(Segment* segment, const F2CPath& trace,
                          size_t first_state, double tolerance);

/**
 * @brief Order up to 64 straight gap strips by marginal area per metre.
 * @param[in] strips Map-checked strips in world coordinates, consumed locally.
 * @param[in] cursor Last measured work position, used only for ordering.
 * @param[in] frame Planning frame for all exported poses.
 * @param[in] config Controller speed and transport limits.
 * @param[in] remaining Uncovered target in the planning frame. When omitted,
 *            use nearest-endpoint ordering without area estimates.
 * @return Bounded work chunks. Each strip starts with a mandatory approach.
 */
std::vector<Segment> BuildRecoverySegments(F2CSwaths strips, F2CPoint cursor,
                                           const std::string& frame,
                                           const Configuration& config,
                                           const F2CCells* remaining = nullptr);

}  // namespace autonomy::task::coverage

#endif  // AUTONOMY_TASK_NAVIGATION_COVERAGE_PATH_SEGMENTS_HPP_
