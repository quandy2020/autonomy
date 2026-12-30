/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/localization/fusion_localizer.hpp"

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"

TEST(FusionLocalizer, PredictsOdometryAndRefinesWithScanMatch) {
    autoloop::robot::FusionLocalizer loc;
    ASSERT_TRUE(loc.Init().ok());

    automsgs::msgs::map_msgs::OccupancyGrid map;
    map.mutable_header()->set_frame_id("map");
    map.mutable_info()->set_width(40);
    map.mutable_info()->set_height(40);
    map.mutable_info()->set_resolution(0.1f);
    map.mutable_info()->mutable_origin()->mutable_position()->set_x(0.0);
    map.mutable_info()->mutable_origin()->mutable_position()->set_y(-2.0);
    for (int i = 0; i < 40 * 40; ++i) {
        map.add_data(0);
    }
    // Wall along x = 2.0m (cell gx = 20) from gy = 5..35.
    for (int gy = 5; gy <= 35; ++gy) {
        map.set_data(gy * 40 + 20, 100);
    }
    ASSERT_TRUE(loc.SetMap(map).ok());

    ASSERT_TRUE(loc.Predict(1'000'000'000, 1.0, 0.0, 0.0).ok());
    ASSERT_TRUE(loc.Predict(2'000'000'000, 1.0, 0.0, 0.0).ok());
    EXPECT_NEAR(loc.pose().pose().pose().pose().position().x(), 1.0, 1e-6);

    // Scan sees wall 1.05m ahead (true robot x=1.0 -> wall at x=2.05m, cell 20).
    std::vector<automsgs::msgs::geometry_msgs::Point> scan;
    for (int i = -5; i <= 5; ++i) {
        scan.push_back(autoloop::common::MakePoint(1.05, 0.1 * i));
    }
    ASSERT_TRUE(loc.CorrectWithScan(scan).ok());
    EXPECT_GE(loc.quality(), 0.8);
    EXPECT_FALSE(loc.degraded(0.3));

    // Completely unmatched scan triggers degradation flag & innovation rejection.
    std::vector<automsgs::msgs::geometry_msgs::Point> bad_scan = {
        autoloop::common::MakePoint(0.1, 0.1),
        autoloop::common::MakePoint(0.2, 0.2)};
    EXPECT_FALSE(loc.CorrectWithScan(bad_scan).ok());
    EXPECT_TRUE(loc.degraded(0.3));
}
