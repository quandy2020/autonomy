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
 * @class autonomy::planning::planner::far_planner::ContourGraph
 * @file contour_graph.hpp
 * @brief FAR contour-chain ordering and surface direction constraints.
 * @details FAR orders contour vertices into a closed front/back chain and
 *          derives one surface direction per neighbour. the native port stores the same
 *          information for grid-derived polygons so contour connections follow
 *          the obstacle surface instead of cutting across it.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "autonomy/planning/planner/far_planner/visibility_graph.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace far_planner {

/**
 * @brief Closed obstacle boundary with its graph vertices ordered along the perimeter.
 */
struct OrderedContour {
    // Obstacle component identity.
    std::uint64_t id = 0;

    // Small isolated obstacle, FAR pillar contour.
    bool pillar = false;

    // Any vertex touches the mapped-area boundary.
    bool boundary = false;

    // Robot lies inside this closed boundary.
    bool robot_inside = false;

    // Graph vertices ordered by boundary arclength.
    std::vector<NodeId> nodes;

    // World position of each ordered vertex.
    std::vector<Pose2d> positions;

    // Normalized arclength in [0, 1) per vertex.
    std::vector<double> parameters;

    // Closed polygon vertices, counter-clockwise.
    std::vector<Pose2d> polygon;
};

/**
 * @brief Geometry constants of FAR's contour surface analysis.
 */
struct SurfaceOptions {
    // FAR kNavClearDist, metres.
    double nav_clear_distance = 0.4;

    // FAR kLeafSize probe length, metres.
    double leaf_size = 0.2;

    // FAR kAngleNoise in radians.
    double angle_noise = 0.17;

    // Distance that saturates the angular margin.
    double near_distance = 12.0;
};

/**
 * @brief Order contour vertices and expose FAR surface direction tests.
 */
class ContourGraph {
public:
    /**
     * @brief Order retained graph vertices along each matching polygon.
     * @param[in] graph Nodes and polygon geometry to associate.
     * @return One chain for each polygon represented by graph vertices.
     */
    static std::vector<OrderedContour> Build(const VisibilityGraph& graph);

    /**
     * @brief Estimate both signed contour tangents at a vertex.
     * @param[in] contour Ordered chain with perimeter positions.
     * @param[in] index Vertex index in the contour.
     * @param[in] options Distance and angular tolerances for tangent estimation.
     * @return Two signed tangents, marked invalid when the chain cannot support them.
     */
    static SurfaceDirections SurfaceAt(const OrderedContour& contour, std::size_t index,
                                       const SurfaceOptions& options = {});

    /**
     * @brief Classify a contour vertex from its signed surface geometry.
     * @param[in] contour Ordered chain with the containing polygon.
     * @param[in] index Vertex index in the contour.
     * @param[in] directions Signed tangents estimated for this vertex.
     * @param[in] options Probe distance and surface tolerances.
     * @return Contour direction class used for chord admission.
     */
    static ContourDirect ClassifyConvexity(const OrderedContour& contour, std::size_t index,
                                           const SurfaceDirections& directions,
                                           const SurfaceOptions& options = {});

    /**
     * @brief Compute the angular tolerance for a connection at the given distance.
     * @param[in] distance Chord length, in metres.
     * @param[in] near_distance Distance scale used to adjust the tolerance, in metres.
     * @param[in] base_noise Base angular tolerance, in radians.
     * @return Adjusted angular tolerance in radians.
     */
    static double AngleNoiseForDistance(double distance, double near_distance,
                                        double base_noise);

    /**
     * @brief Test whether a candidate direction is tangential to the contour.
     * @param[in] dx Candidate X direction component.
     * @param[in] dy Candidate Y direction component.
     * @param[in] directions Estimated signed contour tangents.
     * @param[in] noise_cos Cosine of the accepted angular deviation.
     * @return True when the direction passes the tangent-alignment test.
     */
    static bool AlongContour(double dx, double dy, const SurfaceDirections& directions,
                             double noise_cos);

    /**
     * @brief Test whether a chord can leave the contour through an allowed wedge.
     * @param[in] dx Candidate X direction component.
     * @param[in] dy Candidate Y direction component.
     * @param[in] directions Estimated signed contour tangents.
     * @param[in] direct Vertex convexity or pillar class.
     * @param[in] noise_cos Cosine of the angular tolerance.
     * @return True when that outgoing direction is allowed.
     */
    static bool LeavesSurface(double dx, double dy, const SurfaceDirections& directions,
                              ContourDirect direct, double noise_cos);

    /**
     * @brief Test FAR IsInCoverageDirPairs for an anchor direction.
     * @param[in] directions Signed contour tangents.
     * @param[in] direct Convex/concave class.
     * @param[in] dx Anchor minus vertex X.
     * @param[in] dy Anchor minus vertex Y.
     * @param[in] distance Anchor distance, metres (angle-noise scale).
     * @param[in] options Surface angle/noise constants.
     * @return True when the anchor lies in the allowed coverage wedge.
     */
    static bool Covers(const SurfaceDirections& directions, ContourDirect direct,
                       double dx, double dy, double distance,
                       const SurfaceOptions& options);

    /**
     * @brief Test adjacency on a closed, ordered chain.
     * @param[in] contour Ordered contour chain.
     * @param[in] a First node ID.
     * @param[in] b Second node ID.
     * @return True when both IDs are immediate neighbors, including across the closing edge.
     */
    static bool AdjacentOnContour(const OrderedContour& contour, NodeId a, NodeId b);

    /**
     * @brief Test whether a contour chain stays near the direct chord.
     * @param[in] contour Ordered chain supplying the two nodes.
     * @param[in] a First node ID.
     * @param[in] b Second node ID.
     * @param[in] chord_radius Maximum chain deviation, in metres.
     * @return True when the chord meets the contour-chain shortcut criterion.
     */
    static bool ChainWithinChord(const OrderedContour& contour, NodeId a, NodeId b,
                                 double chord_radius);
};

}  // namespace far_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
