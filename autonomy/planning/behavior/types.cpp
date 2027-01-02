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
 * @file types.cpp
 * @brief Default option resolution and equality helpers for behavior types (implementation).
 */
#include "autonomy/planning/behavior/types.hpp"

namespace autonomy::planning::behavior {
namespace {

bool SamePoint(const Point& a, const Point& b) {
    return a.x() == b.x() && a.y() == b.y() && a.z() == b.z();
}

}  // namespace

bool State::operator==(const State& other) const {
    return SamePoint(position, other.position) && yaw == other.yaw &&
           speed == other.speed && yaw_rate == other.yaw_rate;
}

bool QuinticSegment::operator==(const QuinticSegment& other) const {
    return SamePoint(first, other.first) && SamePoint(second, other.second) &&
           SamePoint(third, other.third) && SamePoint(fourth, other.fourth);
}

bool SpatioTemporalCube::operator==(const SpatioTemporalCube& other) const {
    return x_lb == other.x_lb && x_ub == other.x_ub && y_lb == other.y_lb &&
           y_ub == other.y_ub && t_lb == other.t_lb && t_ub == other.t_ub;
}

bool Branch::operator==(const Branch& other) const {
    return scenario_index == other.scenario_index &&
           probability == other.probability && cost == other.cost &&
           next == other.next && switch_step == other.switch_step &&
           trajectory == other.trajectory &&
           mode_indices == other.mode_indices && reference == other.reference &&
           corridor == other.corridor;
}

bool Decision::operator==(const Decision& other) const {
    return status == other.status && action == other.action &&
           cost == other.cost && shared_steps == other.shared_steps &&
           branches == other.branches && fallback == other.fallback;
}

Options DefaultOptions() {
    Options o;
    o.set_radius(0.3);
    o.set_margin(0.1);
    o.set_max_speed(0.8);
    o.set_acceleration(0.8);
    o.set_max_yaw_rate(1.5);
    o.set_dt(0.1);
    o.set_steps(30);
    o.set_max_shared_steps(10);
    o.set_divergence(0.12);
    o.set_alpha(0.8);
    o.set_switch_cost(0.05);
    o.set_refinement_iterations(3);
    o.set_max_scenarios(16);
    o.set_improvement_tolerance(1e-6);
    o.set_observation_sigma(0.2);
    o.set_model_yielding(false);
    o.set_parallel_roots(false);
    o.set_corridor_radius(0.0);
    o.set_max_yaw_acceleration(0.0);
    o.set_wheel_base(0.0);
    o.set_latency(0.0);
    o.set_ssc_max_inflate(0.0);
    return o;
}

Options ResolveOptions(const Options& raw) {
    Options o = DefaultOptions();
    if (raw.has_radius())
        o.set_radius(raw.radius());
    if (raw.has_margin())
        o.set_margin(raw.margin());
    if (raw.has_max_speed())
        o.set_max_speed(raw.max_speed());
    if (raw.has_acceleration())
        o.set_acceleration(raw.acceleration());
    if (raw.has_max_yaw_rate())
        o.set_max_yaw_rate(raw.max_yaw_rate());
    if (raw.has_dt())
        o.set_dt(raw.dt());
    if (raw.has_steps())
        o.set_steps(raw.steps());
    if (raw.has_max_shared_steps())
        o.set_max_shared_steps(raw.max_shared_steps());
    if (raw.has_divergence())
        o.set_divergence(raw.divergence());
    if (raw.has_alpha())
        o.set_alpha(raw.alpha());
    if (raw.has_switch_cost())
        o.set_switch_cost(raw.switch_cost());
    if (raw.has_refinement_iterations())
        o.set_refinement_iterations(raw.refinement_iterations());
    if (raw.has_max_scenarios())
        o.set_max_scenarios(raw.max_scenarios());
    if (raw.has_improvement_tolerance())
        o.set_improvement_tolerance(raw.improvement_tolerance());
    if (raw.has_observation_sigma())
        o.set_observation_sigma(raw.observation_sigma());
    if (raw.has_model_yielding())
        o.set_model_yielding(raw.model_yielding());
    if (raw.has_parallel_roots())
        o.set_parallel_roots(raw.parallel_roots());
    if (raw.has_corridor_radius())
        o.set_corridor_radius(raw.corridor_radius());
    if (raw.has_max_yaw_acceleration())
        o.set_max_yaw_acceleration(raw.max_yaw_acceleration());
    if (raw.has_wheel_base())
        o.set_wheel_base(raw.wheel_base());
    if (raw.has_latency())
        o.set_latency(raw.latency());
    if (raw.has_ssc_max_inflate())
        o.set_ssc_max_inflate(raw.ssc_max_inflate());
    for (double offset : raw.footprint_offsets())
        o.add_footprint_offsets(offset);
    return o;
}

}  // namespace autonomy::planning::behavior
