/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/chassis/chassis_driver.hpp"

#include <limits>

#include <gtest/gtest.h>

TEST(ChassisDriver, EnforcesAccelLimitsEstopAndKinematics) {
    autoloop::robot::ChassisDriver d;
    ASSERT_TRUE(d.Init({0.5, 0.1, 1.5, 2.0, 2.0, 4.0}).ok());

    autoloop::robot::Twist2D safe{};
    autoloop::robot::WheelVelocities w{};
    // Request 1.5 m/s over dt=0.1s -> clamped by accel limit 2.0*0.1 = 0.2 m/s.
    ASSERT_TRUE(d.ApplyCommand({1.5, 1.0}, 0.1, &safe, &w).ok());
    EXPECT_NEAR(safe.vx, 0.2, 1e-6);
    EXPECT_NEAR(safe.wz, 0.4, 1e-6);

    const auto fk = d.ForwardKinematics(w);
    EXPECT_NEAR(fk.vx, safe.vx, 1e-6);
    EXPECT_NEAR(fk.wz, safe.wz, 1e-6);

    // E-stop immediately forces hard zero velocity.
    d.SetEstop(true);
    ASSERT_TRUE(d.ApplyCommand({1.0, 0.5}, 0.1, &safe, &w).ok());
    EXPECT_DOUBLE_EQ(safe.vx, 0.0);
    EXPECT_DOUBLE_EQ(safe.wz, 0.0);
    EXPECT_DOUBLE_EQ(w.left_mps, 0.0);
    EXPECT_DOUBLE_EQ(w.right_mps, 0.0);

    // Non-finite command fails closed to zero.
    d.SetEstop(false);
    EXPECT_FALSE(d.ApplyCommand({std::numeric_limits<double>::quiet_NaN(), 0.0},
                                0.1, &safe)
                     .ok());
    EXPECT_DOUBLE_EQ(safe.vx, 0.0);
}
