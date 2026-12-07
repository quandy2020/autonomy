/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_state.cpp
 * @brief Session-owned tracking of measured coverage requirements.
 */
#include "autonomy/planning/planner/tare_planner/coverage/coverage_state.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <utility>

#include "autonomy/planning/planner/tare_planner/coverage/coverage_quality.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

using coverage_quality::Completion;
using coverage_quality::KindValid;
using coverage_quality::QualityValid;
using coverage_quality::SensorIndex;
using coverage_quality::SensorValid;

/**
 * @brief Tests completion for either source or independently required sources.
 */
bool UnitComplete(const CoverageUnit& unit) {
    if (!unit.required_sensors)
        return std::max(unit.observed_quality[0], unit.observed_quality[1]) >= unit.required_quality;
    for (auto sensor : {perception::SensorKind::kLidar, perception::SensorKind::kRgbd})
        if ((unit.required_sensors & perception::Mask(sensor)) &&
            unit.observed_quality[SensorIndex(sensor)] < unit.required_quality) return false;
    return true;
}
}  // namespace

void CoverageState::Reset(std::uint64_t epoch) {
    units_.clear(); epoch_ = epoch; ++revision_; ++requirements_revision_;
}
void CoverageState::Upsert(CoverageUnit unit) {
    if (!KindValid(unit.id.kind) || !unit.center.Finite() || !unit.normal.Finite() ||
        !std::isfinite(unit.area) || unit.area <= 0 || !std::isfinite(unit.weight) || unit.weight < 0 ||
        !std::isfinite(unit.tolerance) || unit.tolerance <= 0 ||
        !std::isfinite(unit.required_quality) || unit.required_quality <= 0 ||
        unit.required_quality > 1 || unit.required_sensors > 3)
        throw std::invalid_argument("invalid coverage unit");
    const auto previous = units_.find(unit.id);
    if (previous != units_.end()) {
        const auto& old = previous->second;
        const bool same_geometry = unit.center.x == old.center.x && unit.center.y == old.center.y &&
            unit.center.z == old.center.z && unit.normal.x == old.normal.x &&
            unit.normal.y == old.normal.y && unit.normal.z == old.normal.z &&
            unit.tolerance == old.tolerance;
        if (same_geometry && unit.area == old.area && unit.weight == old.weight &&
            unit.required_quality == old.required_quality && unit.required_sensors == old.required_sensors)
            return;
        unit.observed_quality = same_geometry ? old.observed_quality : std::array<double, 2>{0, 0};
        unit.observed_stamp = same_geometry ? old.observed_stamp : std::array<double, 2>{0, 0};
    } else {
        unit.observed_quality = {0, 0}; unit.observed_stamp = {0, 0};
    }
    unit.pending = !UnitComplete(unit);
    units_[unit.id] = std::move(unit); ++revision_; ++requirements_revision_;
}
bool CoverageState::Confirm(const CoverageId& id, perception::SensorKind sensor,
                            double quality, double stamp) {
    const auto found = units_.find(id);
    if (found == units_.end() || !SensorValid(sensor) || !QualityValid(quality) || quality <= 0 ||
        !std::isfinite(stamp) || stamp < 0) return false;
    auto& unit = found->second;
    const auto index = SensorIndex(sensor);
    if (stamp < unit.observed_stamp[index]) return false;
    const double before = unit.observed_quality[index];
    unit.observed_quality[index] = std::max(before, quality);
    if (quality > before || quality >= unit.required_quality) unit.observed_stamp[index] = stamp;
    unit.pending = !UnitComplete(unit);
    if (unit.observed_quality[index] > before) { ++revision_; return true; }
    return false;
}
double CoverageState::Remaining(const CoverageId& id) const {
    const auto found = units_.find(id);
    if (found == units_.end() || !found->second.pending) return 0;
    const auto& unit = found->second;
    if (!unit.required_sensors)
        return 1 - Completion(std::max(unit.observed_quality[0], unit.observed_quality[1]), unit);
    double completed = 0; unsigned count = 0;
    for (auto sensor : {perception::SensorKind::kLidar, perception::SensorKind::kRgbd})
        if (unit.required_sensors & perception::Mask(sensor)) {
            completed += Completion(unit.observed_quality[SensorIndex(sensor)], unit); ++count;
        }
    return 1 - completed / count;
}
bool CoverageState::Complete(const CoverageId& id) const {
    const auto found = units_.find(id); return found != units_.end() && !found->second.pending;
}
void CoverageState::Remove(const CoverageId& id) {
    if (units_.erase(id)) { ++revision_; ++requirements_revision_; }
}
void CoverageState::Invalidate(const CoverageId& id) {
    const auto found = units_.find(id); if (found == units_.end()) return;
    found->second.observed_quality = {0, 0}; found->second.observed_stamp = {0, 0};
    found->second.pending = true; ++revision_; ++requirements_revision_;
}
std::size_t CoverageState::PendingCount() const {
    return std::count_if(units_.begin(), units_.end(), [](const auto& item) { return item.second.pending; });
}
void CoverageState::InvalidateSources(perception::SensorMask sources) {
    if (!sources || sources > 3) throw std::invalid_argument("invalid lost observation sources");
    for (auto& entry : units_) {
        auto& unit = entry.second;
        for (unsigned i = 0; i < 2; ++i)
            if (sources & (1U << i)) {
                unit.observed_quality[i] = 0;
                unit.observed_stamp[i] = 0;
            }
        unit.pending = !UnitComplete(unit);
    }
    ++revision_; ++requirements_revision_;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
