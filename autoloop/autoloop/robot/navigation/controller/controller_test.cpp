/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/navigation/controller/controller.hpp"

#include <gtest/gtest.h>

TEST(Controller, TracksPathWithPurePursuitAndAvoidsObstacleWithMpc) {
    autoloop::robot::Controller ctrl;
    ASSERT_TRUE(ctrl.Init().ok());

    const std::vector<std::pair<double, double>> path = {
        {0.0, 0.0}, {0.5, 0.0}, {1.0, 0.4}, {2.0, 0.6}};
    autoloop::robot::ControlCmd cmd{};

    // Obstacle-free: Pure Pursuit drives forward and turns left toward y > 0.
    ASSERT_TRUE(ctrl.Compute({0.0, 0.0, 0.0}, path, {}, &cmd).ok());
    EXPECT_GT(cmd.vx, 0.0);
    EXPECT_GT(cmd.wz, 0.0);

    // At goal: stops cleanly.
    ASSERT_TRUE(ctrl.Compute({1.98, 0.59, 0.0}, path, {}, &cmd).ok());
    EXPECT_DOUBLE_EQ(cmd.vx, 0.0);
    EXPECT_DOUBLE_EQ(cmd.wz, 0.0);

    // Obstacle directly ahead at (0.6, 0.0): MPC steers around with non-zero yaw rate.
    ASSERT_TRUE(ctrl.Compute({0.0, 0.0, 0.0}, path, {{0.6, 0.0}}, &cmd).ok());
    EXPECT_NE(cmd.wz, 0.0);
}
