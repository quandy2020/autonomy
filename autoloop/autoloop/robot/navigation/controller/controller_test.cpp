/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/navigation/controller/controller.hpp"

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"

TEST(Controller, TracksPathWithPurePursuitAndAvoidsObstacleWithMpc) {
    autoloop::robot::Controller ctrl;
    ASSERT_TRUE(ctrl.Init().ok());

    automsgs::msgs::nav_msgs::Path path;
    for (const auto& [x, y] :
         std::vector<std::pair<double, double>>{{0.0, 0.0},
                                                {0.5, 0.0},
                                                {1.0, 0.4},
                                                {2.0, 0.6}}) {
        auto* ps = path.add_poses();
        ps->mutable_pose()->mutable_position()->set_x(x);
        ps->mutable_pose()->mutable_position()->set_y(y);
    }
    automsgs::msgs::geometry_msgs::Twist cmd;

    // Obstacle-free: Pure Pursuit drives forward and turns left toward y > 0.
    ASSERT_TRUE(
        ctrl.Compute(autoloop::common::MakePose2D(0.0, 0.0, 0.0), path, {},
                     &cmd)
            .ok());
    EXPECT_GT(cmd.linear().x(), 0.0);
    EXPECT_GT(cmd.angular().z(), 0.0);

    // At goal: stops cleanly.
    ASSERT_TRUE(
        ctrl.Compute(autoloop::common::MakePose2D(1.98, 0.59, 0.0), path, {},
                     &cmd)
            .ok());
    EXPECT_DOUBLE_EQ(cmd.linear().x(), 0.0);
    EXPECT_DOUBLE_EQ(cmd.angular().z(), 0.0);

    // Obstacle directly ahead at (0.6, 0.0): MPC steers around with non-zero yaw rate.
    ASSERT_TRUE(ctrl.Compute(autoloop::common::MakePose2D(0.0, 0.0, 0.0), path,
                             {autoloop::common::MakePoint(0.6, 0.0)}, &cmd)
                    .ok());
    EXPECT_NE(cmd.angular().z(), 0.0);
}
