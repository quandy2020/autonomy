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
 * @file types.hpp
 * @brief Native C++ data structures and proto3 Options resolvers for mobile
 *        robot behavior planning (EPSILON + MARC).
 */

#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <vector>

#include "automsgs/msgs/geometry_msgs/point.pb.h"
#include "automsgs/msgs/nav_msgs/agent.pb.h"
#include "autonomy/planning/proto/behavior.pb.h"

namespace autonomy::planning::behavior {

/** @brief Double-precision planar point; only x and y participate in planning. */
using Point = automsgs::msgs::geometry_msgs::Point;

/** @brief Predicted circular obstacle using world-frame pose and velocity. */
using Obstacle = automsgs::msgs::nav_msgs::Agent;

/** @brief Static swept-disc collision predicate on an immutable map snapshot. */
using MapCheck = std::function<bool(const Point&, const Point&, double)>;

/**
 * @brief Optional local static clearance query returning distance (m) to the
 *        nearest blocked cell within @p max_range and outward unit gradient
 *        (gx, gy) in the planning frame.
 */
using ClearanceCheck =
    std::function<double(const Point&, double, double&, double&)>;

/**
 * @brief Local semantic actions for a forward-driving differential base.
 */
enum Action : int {
    kFollow = 0,
    kYield = 1,
    kLeft = 2,
    kRight = 3,
    kBrake = 4,
};

/**
 * @brief Planning outcome status returned in Decision::status.
 */
enum Status : int {
    kInvalidInput = 0,
    kInfeasible = 1,
    kSuccess = 2,
};

/**
 * @brief Planar robot kinematic state in SI units (m, rad, m/s, rad/s).
 */
struct State {
    Point position;
    double yaw = 0.0;
    double speed = 0.0;
    double yaw_rate = 0.0;

    /**
     * @brief Exact component-wise equality check.
     * @param[in] other Right-hand state to compare.
     * @return True when position, yaw, speed, and yaw_rate are identical.
     */
    bool operator==(const State& other) const;
};

/**
 * @brief Alternative constant-velocity intent modes for a single observed agent.
 */
struct AgentModes {
    std::vector<Obstacle> modes;
    std::vector<double> weights;
};

/**
 * @brief Predicted reactive progress along each obstacle's nominal velocity (s).
 */
struct AgentProgress {
    std::vector<double> time;
};

/**
 * @brief Weighted joint prediction scenario containing all dynamic obstacles.
 */
struct Scenario {
    double weight = 1.0;
    std::vector<Obstacle> obstacles;
};

/**
 * @brief Synchronized single-cycle planning request in one fixed planning frame.
 */
struct Request {
    State robot;
    Point local_goal;
    Action ongoing = kFollow;
    std::vector<Scenario> scenarios;
    // Independent per-agent modes (mutually exclusive with scenarios).
    std::vector<AgentModes> predictions;
    // Positive monotonic measurement timestamp (s) for cross-cycle belief updates.
    std::optional<double> observation_time;
};

/**
 * @brief Interior control points 1..4 of a C2 quintic Bezier segment.
 *
 * Segment endpoints are the corresponding Branch::trajectory samples.
 */
struct QuinticSegment {
    Point first;
    Point second;
    Point third;
    Point fourth;

    /**
     * @brief Exact component-wise equality check.
     * @param[in] other Right-hand segment to compare.
     * @return True when all four interior control points match.
     */
    bool operator==(const QuinticSegment& other) const;
};

/**
 * @brief Axis-aligned 3D spatio-temporal corridor cube [x_lb, x_ub] x
 *        [y_lb, y_ub] x [t_lb, t_ub] adapted from EPSILON SscMap.
 */
struct SpatioTemporalCube {
    double x_lb = 0.0;
    double x_ub = 0.0;
    double y_lb = 0.0;
    double y_ub = 0.0;
    double t_lb = 0.0;
    double t_ub = 0.0;

    /**
     * @brief Exact component-wise equality check.
     * @param[in] other Right-hand cube to compare.
     * @return True when all six spatial and temporal bounds match.
     */
    bool operator==(const SpatioTemporalCube& other) const;
};

/**
 * @brief Single scenario-conditioned contingency branch in the decision tree.
 */
struct Branch {
    std::uint32_t scenario_index = 0;
    double probability = 0.0;
    double cost = 0.0;
    Action next = kFollow;
    int switch_step = 0;
    std::vector<State> trajectory;
    // One index per predicted agent; -1 denotes the union of its modes.
    std::vector<int> mode_indices;
    // Certified C2 quintic Bezier segments; empty if certification fails.
    std::vector<QuinticSegment> reference;
    // Certified EPSILON spatio-temporal corridor cubes; empty if disabled/failed.
    std::vector<SpatioTemporalCube> corridor;

    /**
     * @brief Exact component-wise equality check.
     * @param[in] other Right-hand branch to compare.
     * @return True when all branch metadata and trajectories match.
     */
    bool operator==(const Branch& other) const;
};

/**
 * @brief Receding-horizon contingency decision returned by PomdpPlanner.
 */
struct Decision {
    Status status = kInvalidInput;
    Action action = kBrake;
    double cost = 0.0;
    int shared_steps = 0;
    std::vector<Branch> branches;
    std::vector<State> fallback;

    /**
     * @brief Exact component-wise equality check.
     * @param[in] other Right-hand decision to compare.
     * @return True when status, action, cost, branches, and fallback match.
     */
    bool operator==(const Decision& other) const;
};

/**
 * @brief Return mobile-base default planning options.
 * @return Fully populated proto3 Options message.
 */
Options DefaultOptions();

/**
 * @brief Populate omitted optional fields in @p raw with mobile-base defaults
 *        while preserving explicit zero values.
 * @param[in] raw Caller-supplied partial or complete Options message.
 * @return Resolved Options message with every field explicitly set.
 */
Options ResolveOptions(const Options& raw);

}  // namespace autonomy::planning::behavior
