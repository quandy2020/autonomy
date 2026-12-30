/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/imu/imu_driver.hpp"

#include <limits>

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"

TEST(ImuDriver, RemovesBiasAndRejectsSaturationOrNaN) {
    autoloop::robot::ImuDriver d;
    ASSERT_TRUE(d.Init({0.02, 50.0, 10.0, 50'000'000}).ok());

    auto MakeImu = [](int64_t ns, double ax, double ay, double az, double gx,
                      double gy, double gz) {
        automsgs::msgs::sensor_msgs::Imu m;
        autoloop::common::SetHeaderStampNs(m.mutable_header(), ns, "imu_link");
        m.mutable_linear_acceleration()->set_x(ax);
        m.mutable_linear_acceleration()->set_y(ay);
        m.mutable_linear_acceleration()->set_z(az);
        m.mutable_angular_velocity()->set_x(gx);
        m.mutable_angular_velocity()->set_y(gy);
        m.mutable_angular_velocity()->set_z(gz);
        return m;
    };

    const auto raw = MakeImu(1'000'000'000, 0.0, 0.0, 9.81, 0.0, 0.0, 0.52);
    automsgs::msgs::sensor_msgs::Imu cal;
    ASSERT_TRUE(d.Process(raw, &cal).ok());
    EXPECT_NEAR(cal.angular_velocity().z(), 0.50, 1e-9);
    EXPECT_TRUE(d.IsHealthy(1'020'000'000));
    EXPECT_FALSE(d.IsHealthy(1'100'000'000));

    // Saturated acceleration must fail and increment fault_count.
    const auto sat = MakeImu(1'010'000'000, 90.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    EXPECT_FALSE(d.Process(sat, &cal).ok());
    const auto nan_s = MakeImu(1'020'000'000,
                               std::numeric_limits<double>::quiet_NaN(), 0.0,
                               9.81, 0.0, 0.0, 0.0);
    EXPECT_FALSE(d.Process(nan_s, &cal).ok());
    EXPECT_EQ(d.fault_count(), 2U);
}
