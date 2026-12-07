/*
 * Based on TARE Planner by Chao Cao, distributed under BSD terms.
 * Native adaptation Copyright 2026 The Openbot Authors.
 */
/**
 * @file lidar_depth_buffer.hpp
 * @brief Spherical depth bins for TARE viewpoint occlusion prediction.
 */
#pragma once

#include <array>
#include <optional>

#include "autonomy/common/observation/data/sensor_observation.hpp"

namespace autonomy {
namespace planning {
namespace planner {
namespace tare_planner {

/**
 * @brief Retain the nearest obstacle range in each spherical direction.
 */
class LidarDepthBuffer {
public:
    /**
     * @brief Start with every bin unobserved.
     * @param[in] sample_resolution_m Linear spacing of obstacle samples.
     */
    explicit LidarDepthBuffer(double sample_resolution_m);

    /**
     * @brief Register a return and inflate its angular footprint.
     * @param[in] offset World-aligned displacement from the sensor origin.
     */
    void AddReturn(const perception::Vec3& offset);

    /**
     * @brief Test the upstream nearest-return rule for a candidate target.
     * @param[in] offset World-aligned displacement from the sensor origin.
     * @param[in] tolerance_m Allowed depth difference behind a return.
     * @return True if a covered bin permits the target or any bin is unknown,
     *     false if all tested bins occlude it, and nullopt outside the model.
     */
    std::optional<bool> Visible(const perception::Vec3& offset,
                                double tolerance_m) const;

private:
    /**
     * @brief Compute and clip the upstream angular footprint.
     * @param[in] offset Displacement from the sensor origin.
     * @param[in] range_m Length of the displacement.
     * @return Inclusive first and last row, then first and last column.
     */
    std::array<int, 4> Bounds(const perception::Vec3& offset,
                              double range_m) const;

    // The upstream sensor has 360 degrees of azimuth at two-degree spacing.
    static constexpr int kColumns = 180;

    // Its elevation band spans 24 degrees at two-degree spacing.
    static constexpr int kRows = 12;

    // Linear inflation distance used when converting a return to angular bins.
    double inflated_resolution_m_;

    // Nearest measured depth, with infinity representing an unobserved bin.
    std::array<float, kRows * kColumns> nearest_;
};

}  // namespace tare_planner
}  // namespace planner
}  // namespace planning
}  // namespace autonomy
