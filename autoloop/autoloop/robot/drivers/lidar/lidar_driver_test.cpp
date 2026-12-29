/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/lidar/lidar_driver.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

TEST(LidarDriver, FiltersRangeAndNaNAndEnforcesWatchdog) {
    autoloop::robot::LidarDriver d;
    autoloop::robot::LidarConfig cfg = autoloop::robot::DefaultLidarConfig();
    cfg.min_range_m = 0.2;
    cfg.max_range_m = 20.0;
    cfg.min_intensity = 1.0;
    cfg.watchdog_timeout_ns = 100'000'000;
    ASSERT_TRUE(d.Init(cfg).ok());
    EXPECT_TRUE(d.ok());

    autoloop::robot::LaserScan scan;
    scan.mono_ns = 1'000'000'000;
    scan.angle_min_rad = 0.0;
    scan.angle_increment_rad = 0.5;
    scan.ranges = {0.1, 2.0, std::numeric_limits<double>::quiet_NaN(), 25.0,
                   4.0};
    scan.intensities = {10.0, 5.0, 5.0, 5.0, 0.5};  // last rejected by intensity

    std::vector<autoloop::robot::Point2D> pts;
    ASSERT_TRUE(d.ProcessScan(scan, &pts).ok());
    ASSERT_EQ(pts.size(), 1U);
    EXPECT_NEAR(pts[0].x, 2.0 * std::cos(0.5), 1e-6);
    EXPECT_NEAR(pts[0].y, 2.0 * std::sin(0.5), 1e-6);
    EXPECT_EQ(d.rejected_beams(), 4U);
    EXPECT_TRUE(d.IsHealthy(1'050'000'000));
    EXPECT_FALSE(d.IsHealthy(1'200'000'000));

    // Backward timestamp must be rejected.
    scan.mono_ns = 900'000'000;
    EXPECT_FALSE(d.ProcessScan(scan, &pts).ok());
}
