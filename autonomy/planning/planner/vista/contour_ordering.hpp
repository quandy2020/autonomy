/* Copyright 2026 The Openbot Authors. */
/**
 * @file contour_ordering.hpp
 * @brief FAR contour-chain ordering and surface direction constraints.
 * @details FAR orders contour vertices into a closed front/back chain and
 *          derives one surface direction per neighbour. Vista stores the same
 *          information for grid-derived polygons so contour connections follow
 *          the obstacle surface instead of cutting across it.
 */
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "autonomy/planning/planner/vista/visibility_graph.hpp"

namespace autonomy::planning::planner::vista {

/** @brief Closed obstacle boundary with its graph vertices ordered along the perimeter. */
struct OrderedContour {
    std::uint64_t id = 0;  ///< Obstacle component identity.
    bool pillar = false;  ///< Small isolated obstacle, FAR pillar contour.
    bool boundary = false;  ///< Any vertex touches the mapped-area boundary.
    bool robot_inside = false;  ///< Robot lies inside this closed boundary.
    std::vector<NodeId> nodes;  ///< Graph vertices ordered by boundary arclength.
    std::vector<Pose2d> positions;  ///< World position of each ordered vertex.
    std::vector<double> parameters;  ///< Normalized arclength in [0, 1) per vertex.
    std::vector<Pose2d> polygon;  ///< Closed polygon vertices, counter-clockwise.
};

/** @brief Geometry constants of FAR's contour surface analysis. */
struct SurfaceOptions {
    double nav_clear_distance = 0.4;  ///< FAR kNavClearDist, metres.
    double leaf_size = 0.2;  ///< FAR kLeafSize probe length, metres.
    double angle_noise = 0.17;  ///< FAR kAngleNoise in radians.
    double near_distance = 12.0;  ///< Distance that saturates the angular margin.
};

/** @brief Order contour vertices and expose FAR surface direction tests. */
class ContourOrdering {
public:
    /** @brief Build one ordered chain per polygon that has graph vertices. */
    static std::vector<OrderedContour> Build(const VisibilityGraph& graph);

    /**
     * @brief Signed tangents for one ordered vertex, ported from FAR.
     * @details Reproduces ContourGraph::AnalysisSurfAngleAndConvexity: walk the
     *          chain until the first vertex at least kNavClearDist away, then
     *          project a tangent through that segment.
     */
    static SurfaceDirections SurfaceAt(const OrderedContour& contour, std::size_t index,
                                       const SurfaceOptions& options = {});

    /**
     * @brief FAR IsConvexPoint classification from the surface topology.
     * @details Probe one leaf beyond the tangent sum and compare polygon
     *          membership with the robot side; straight walls stay unknown.
     */
    static ContourDirect ClassifyConvexity(const OrderedContour& contour, std::size_t index,
                                           const SurfaceDirections& directions,
                                           const SurfaceOptions& options = {});

    /** @brief FAR MarginAngleNoise: widen the margin for short chords. */
    static double AngleNoiseForDistance(double distance, double near_distance,
                                        double base_noise);

    /**
     * @brief FAR IsInContourDirPairs: is a direction tangential to the surface.
     * @param noise_cos Cosine of the accepted angular deviation.
     */
    static bool AlongContour(double dx, double dy, const SurfaceDirections& directions,
                             double noise_cos);

    /**
     * @brief FAR IsOutReducedDirs: may an edge leave this vertex in this direction.
     * @details A convex vertex admits the two along-wall wedges; a concave
     *          vertex admits the notch opening. Pillars admit every direction.
     */
    static bool LeavesSurface(double dx, double dy, const SurfaceDirections& directions,
                              ContourDirect direct, double noise_cos);

    /** @return True when both nodes are adjacent on the same ordered contour. */
    static bool AdjacentOnContour(const OrderedContour& contour, NodeId a, NodeId b);

    /**
     * @brief FAR IsCTNodesConnectFromContour: the chain between two vertices
     *        stays inside the cylinder around their direct chord.
     * @param chord_radius Cylinder radius, metres.
     * @return True when the contour path is a usable shortcut for the chord.
     */
    static bool ChainWithinChord(const OrderedContour& contour, NodeId a, NodeId b,
                                 double chord_radius);
};

}  // namespace autonomy::planning::planner::vista
