/*
 * Based on TARE Planner by Chao Cao, distributed under BSD terms.
 * Native adaptation Copyright 2026 The Openbot Authors.
 */
/**
 * @file lidar_depth_buffer.cpp
 * @brief Nearest-return update and visibility checks on the TARE angular grid.
 */
#include "autonomy/planning/planner/tare_planner/observation/lidar_depth_buffer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {
namespace {

constexpr double kRadiansToDegrees = 57.2957;
constexpr double kBinDegrees = 2.0;
constexpr double kVerticalOffsetDegrees = 78.0;
constexpr double kRangeEpsilonM = 1e-4;

/**
 * @brief Compute the same azimuth approximation used to select TARE bins.
 * @param[in] y Lateral component as a single-precision coordinate.
 * @param[in] x Forward component as a single-precision coordinate.
 * @return Signed azimuth in radians.
 */
float ApproximateAzimuth(float y, float x) {
    constexpr double kPi = 3.14159265358979323846;
    const float abs_y = std::abs(y);
    const float abs_x = std::abs(x);
    if (abs_x == 0 && abs_y == 0) {
        return 0;
    }
    const bool invert = abs_y > abs_x;
    const float ratio = invert ? abs_x / abs_y : abs_y / abs_x;
    float angle = (0.97239411F - 0.19194795F * ratio * ratio) * ratio;
    if (invert) {
        angle = static_cast<float>(kPi / 2 - angle);
    }
    if (x < 0) {
        angle = static_cast<float>(kPi - angle);
    }
    return std::copysign(angle, y);
}

}  // namespace

LidarDepthBuffer::LidarDepthBuffer(double sample_resolution_m)
    : inflated_resolution_m_(2 * sample_resolution_m) {
    if (!std::isfinite(inflated_resolution_m_) || inflated_resolution_m_ <= 0) {
        throw std::invalid_argument("invalid TARE LiDAR sample resolution");
    }
    nearest_.fill(std::numeric_limits<float>::infinity());
}

std::array<int, 4> LidarDepthBuffer::Bounds(const perception::Vec3& offset,
                                           double range_m) const {
    const double azimuth =
        ApproximateAzimuth(static_cast<float>(offset.y),
                           static_cast<float>(offset.x));
    const double polar_angle =
        std::acos(std::clamp(offset.z / range_m, -1.0, 1.0));
    const int column = static_cast<int>(std::round(
        (azimuth * kRadiansToDegrees + 180.0) / kBinDegrees));
    const int row = static_cast<int>(std::round(
        (polar_angle * kRadiansToDegrees - kVerticalOffsetDegrees) /
        kBinDegrees));
    const double span = std::ceil(inflated_resolution_m_ / range_m *
                                  kRadiansToDegrees / kBinDegrees);
    const int radius = static_cast<int>(std::min(2.0 * kColumns, span)) / 2;
    return {std::max(0, row - radius), std::min(kRows - 1, row + radius),
            std::max(0, column - radius),
            std::min(kColumns - 1, column + radius)};
}

void LidarDepthBuffer::AddReturn(const perception::Vec3& offset) {
    const double range = offset.Norm();
    if (!std::isfinite(range) || range < kRangeEpsilonM ||
        range > std::numeric_limits<float>::max()) {
        return;
    }
    const auto [first_row, last_row, first_column, last_column] =
        Bounds(offset, range);
    for (int row = first_row; row <= last_row; ++row) {
        for (int column = first_column; column <= last_column; ++column) {
            auto& depth = nearest_[row * kColumns + column];
            depth = std::min(depth, static_cast<float>(range));
        }
    }
}

std::optional<bool> LidarDepthBuffer::Visible(const perception::Vec3& offset,
                                              double tolerance_m) const {
    const double range = offset.Norm();
    if (!std::isfinite(range) || range < kRangeEpsilonM ||
        range > std::numeric_limits<float>::max() ||
        !std::isfinite(tolerance_m) || tolerance_m < 0) {
        return std::nullopt;
    }
    const auto [first_row, last_row, first_column, last_column] =
        Bounds(offset, range);
    if (first_row > last_row || first_column > last_column) {
        return std::nullopt;
    }
    for (int row = first_row; row <= last_row; ++row) {
        for (int column = first_column; column <= last_column; ++column) {
            if (range < nearest_[row * kColumns + column] + tolerance_m) {
                return true;
            }
        }
    }
    return false;
}

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
