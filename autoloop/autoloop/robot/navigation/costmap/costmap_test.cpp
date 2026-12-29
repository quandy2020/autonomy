/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/navigation/costmap/costmap.hpp"

#include <gtest/gtest.h>

TEST(Costmap, MarksLethalObstaclesAndInflatesDecay) {
    autoloop::robot::Costmap cm;
    ASSERT_TRUE(cm.Init(30, 30, 0.1, 0.0, 0.0).ok());
    ASSERT_TRUE(cm.MarkObstacleWorld(1.5, 1.5));
    int gx = 0, gy = 0;
    ASSERT_TRUE(cm.WorldToGrid(1.5, 1.5, &gx, &gy));
    EXPECT_EQ(cm.GetCost(gx, gy), autoloop::robot::Costmap::kLethal);

    cm.Inflate(0.5, 0.2);
    EXPECT_EQ(cm.GetCost(gx + 1, gy), autoloop::robot::Costmap::kInscribed);
    EXPECT_GT(cm.GetCost(gx + 3, gy), autoloop::robot::Costmap::kFree);
    EXPECT_LT(cm.GetCost(gx + 3, gy), autoloop::robot::Costmap::kInscribed);
    EXPECT_EQ(cm.GetCost(0, 0), autoloop::robot::Costmap::kFree);
}
