/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/lidar/lidar_driver.hpp"

#include <cmath>
#include <limits>
#include <vector>

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"

TEST(LidarDriver, FiltersRangeAndNaNAndEnforcesWatchdog) {
    autoloop::robot::LidarDriver d;
    autoloop::robot::LidarConfig cfg = autoloop::robot::DefaultLidarConfig();
    cfg.min_range_m = 0.2;
    cfg.max_range_m = 20.0;
    cfg.min_intensity = 1.0;
    cfg.watchdog_timeout_ns = 100'000'000;
    ASSERT_TRUE(d.Init(cfg).ok());
    EXPECT_TRUE(d.ok());

    automsgs::msgs::sensor_msgs::LaserScan scan;
    autoloop::common::SetHeaderStampNs(scan.mutable_header(), 1'000'000'000,
                                       "laser");
    scan.set_angle_min(0.0f);
    scan.set_angle_increment(0.5f);
    for (float r :
         {0.1f, 2.0f, std::numeric_limits<float>::quiet_NaN(), 25.0f, 4.0f}) {
        scan.add_ranges(r);
    }
    for (float inten : {10.0f, 5.0f, 5.0f, 5.0f, 0.5f}) {
        scan.add_intensities(inten);
    }

    std::vector<automsgs::msgs::geometry_msgs::Point> pts;
    ASSERT_TRUE(d.ProcessScan(scan, &pts).ok());
    ASSERT_EQ(pts.size(), 1U);
    EXPECT_NEAR(pts[0].x(), 2.0 * std::cos(0.5), 1e-5);
    EXPECT_NEAR(pts[0].y(), 2.0 * std::sin(0.5), 1e-5);
    EXPECT_EQ(d.rejected_beams(), 4U);
    EXPECT_TRUE(d.IsHealthy(1'050'000'000));
    EXPECT_FALSE(d.IsHealthy(1'200'000'000));

    // Backward timestamp must be rejected.
    autoloop::common::SetHeaderStampNs(scan.mutable_header(), 900'000'000,
                                       "laser");
    EXPECT_FALSE(d.ProcessScan(scan, &pts).ok());
}
