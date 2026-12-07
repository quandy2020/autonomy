/* Copyright 2026 The Openbot Authors. */
/**
 * @file coverage_fusion.cpp
 * @brief Normalized quality improvement from predicted observations.
 */
#include "autonomy/planning/planner/tare_planner/coverage/coverage_fusion.hpp"

#include <algorithm>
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
 * @brief Validates every reservation before calculation or accumulation.
 */
void ValidateSelection(const CoverageSelection& selected) {
    for (const auto& item : selected.geometry)
        if (!KindValid(item.first.kind) || !QualityValid(item.second))
            throw std::invalid_argument("invalid predicted geometric reservation");
    for (const auto& item : selected.sources)
        if (!KindValid(item.first.first.kind) || !SensorValid(item.first.second) ||
            !QualityValid(item.second))
            throw std::invalid_argument("invalid predicted source reservation");
}
/**
 * @brief Aggregated raw maxima retaining independent sources and their union.
 */
struct PredictedQuality {
    // Any-source maximum per stable unit.
    std::map<CoverageId, double> geometry;

    // Independent LiDAR and RGB-D maxima per unit.
    std::map<CoverageId, std::array<double, 2>> sources;
};
/**
 * @brief Validates and aggregates once, avoiding per-unit rescans of contributions.
 */
PredictedQuality Aggregate(const std::vector<CoverageContribution>& contributions) {
    PredictedQuality result;
    for (const auto& item : contributions) {
        if (!KindValid(item.id.kind) || !SensorValid(item.sensor) || !QualityValid(item.quality))
            throw std::invalid_argument("invalid coverage contribution");
        auto& geometry = result.geometry[item.id];
        geometry = std::max(geometry, item.quality);
        auto& quality = result.sources[item.id][SensorIndex(item.sensor)];
        quality = std::max(quality, item.quality);
    }
    return result;
}
}  // namespace

std::map<CoverageId, double> CoverageFusion::Fuse(const std::vector<CoverageContribution>& contributions) {
    return Aggregate(contributions).geometry;
}
double CoverageFusion::Gain(const CoverageState& state,
    const std::vector<CoverageContribution>& contributions, const std::map<CoverageId, double>& selected,
    const std::array<double, 3>& scales) {
    CoverageSelection selection; selection.geometry = selected;
    return MarginalGain(state, contributions, selection, scales);
}
void CoverageFusion::Accumulate(const std::vector<CoverageContribution>& contributions,
                                CoverageSelection& selected) {
    ValidateSelection(selected);
    const auto predicted = Aggregate(contributions);
    for (const auto& item : predicted.geometry) {
        auto& quality = selected.geometry[item.first]; quality = std::max(quality, item.second);
    }
    for (const auto& item : predicted.sources)
        for (auto sensor : {perception::SensorKind::kLidar, perception::SensorKind::kRgbd}) {
            const double quality = item.second[SensorIndex(sensor)];
            if (quality <= 0) continue;
            auto& reservation = selected.sources[{item.first, sensor}];
            reservation = std::max(reservation, quality);
        }
}
double CoverageFusion::MarginalGain(const CoverageState& state,
    const std::vector<CoverageContribution>& contributions, const CoverageSelection& selected,
    const std::array<double, 3>& scales) {
    for (double scale : scales)
        if (!std::isfinite(scale) || scale <= 0)
            throw std::invalid_argument("coverage reference scale must be positive");
    ValidateSelection(selected);
    const auto predicted = Aggregate(contributions);
    double gain = 0;
    for (const auto& item : predicted.geometry) {
        const auto found = state.units().find(item.first);
        if (found == state.units().end()) continue;
        const auto& unit = found->second;
        double improvement = 0;
        if (!unit.required_sensors) {
            const auto reserved = selected.geometry.find(item.first);
            const double baseline = std::max({unit.observed_quality[0], unit.observed_quality[1],
                reserved == selected.geometry.end() ? 0.0 : reserved->second});
            improvement = std::max(0.0, Completion(item.second, unit) - Completion(baseline, unit));
        } else {
            unsigned count = 0;
            for (auto sensor : {perception::SensorKind::kLidar, perception::SensorKind::kRgbd}) {
                if (!(unit.required_sensors & perception::Mask(sensor))) continue;
                ++count;
                const auto reserved = selected.sources.find({item.first, sensor});
                const auto index = SensorIndex(sensor);
                const double baseline = std::max(unit.observed_quality[index],
                    reserved == selected.sources.end() ? 0.0 : reserved->second);
                improvement += std::max(0.0,
                    Completion(predicted.sources.at(item.first)[index], unit) - Completion(baseline, unit));
            }
            improvement /= count;
        }
        gain += unit.area * unit.weight * improvement / scales[static_cast<std::size_t>(unit.id.kind)];
    }
    return gain;
}
}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
