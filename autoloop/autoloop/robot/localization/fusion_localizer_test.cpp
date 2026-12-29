/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/localization/fusion_localizer.hpp"

#include <gtest/gtest.h>

TEST(FusionLocalizer, PredictsOdometryAndRefinesWithScanMatch) {
    autoloop::robot::FusionLocalizer loc;
    ASSERT_TRUE(loc.Init().ok());

    autoloop::robot::OccupancyMap2D map;
    map.width = 40;
    map.height = 40;
    map.resolution_m = 0.1;
    map.origin_x = 0.0;
    map.origin_y = -2.0;
    map.cells.assign(40 * 40, 0);
    // Wall along x = 2.0m (cell gx = 20) from gy = 5..35.
    for (int gy = 5; gy <= 35; ++gy) {
        map.cells[gy * 40 + 20] = 100;
    }
    ASSERT_TRUE(loc.SetMap(map).ok());

    ASSERT_TRUE(loc.Predict(1'000'000'000, 1.0, 0.0, 0.0).ok());
    ASSERT_TRUE(loc.Predict(2'000'000'000, 1.0, 0.0, 0.0).ok());
    EXPECT_NEAR(loc.pose().x, 1.0, 1e-6);

    // Scan sees wall 1.05m ahead (true robot x=1.0 -> wall at x=2.05m, cell 20).
    std::vector<std::pair<double, double>> scan;
    for (int i = -5; i <= 5; ++i) {
        scan.emplace_back(1.05, 0.1 * i);
    }
    ASSERT_TRUE(loc.CorrectWithScan(scan).ok());
    EXPECT_GE(loc.quality(), 0.8);
    EXPECT_FALSE(loc.degraded(0.3));

    // Completely unmatched scan triggers degradation flag & innovation rejection.
    std::vector<std::pair<double, double>> bad_scan = {{0.1, 0.1}, {0.2, 0.2}};
    EXPECT_FALSE(loc.CorrectWithScan(bad_scan).ok());
    EXPECT_TRUE(loc.degraded(0.3));
}
