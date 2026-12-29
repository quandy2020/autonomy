/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/imu/imu_driver.hpp"

#include <limits>

#include <gtest/gtest.h>

TEST(ImuDriver, RemovesBiasAndRejectsSaturationOrNaN) {
    autoloop::robot::ImuDriver d;
    ASSERT_TRUE(d.Init({0.02, 50.0, 10.0, 50'000'000}).ok());

    autoloop::robot::ImuSample raw{1'000'000'000, 0.0, 0.0, 9.81, 0.0, 0.0, 0.52};
    autoloop::robot::ImuSample cal{};
    ASSERT_TRUE(d.Process(raw, &cal).ok());
    EXPECT_NEAR(cal.gz, 0.50, 1e-9);
    EXPECT_TRUE(d.IsHealthy(1'020'000'000));
    EXPECT_FALSE(d.IsHealthy(1'100'000'000));

    // Saturated acceleration must fail and increment fault_count.
    autoloop::robot::ImuSample sat{1'010'000'000, 90.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    EXPECT_FALSE(d.Process(sat, &cal).ok());
    autoloop::robot::ImuSample nan_s{1'020'000'000,
                                     std::numeric_limits<double>::quiet_NaN(),
                                     0.0, 9.81, 0.0, 0.0, 0.0};
    EXPECT_FALSE(d.Process(nan_s, &cal).ok());
    EXPECT_EQ(d.fault_count(), 2U);
}
