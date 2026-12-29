/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/navigation/planner/planner.hpp"

#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "robot/navigation/planner/behavior_tree.hpp"

TEST(Planner, AstarNavigatesAroundWallAndBehaviorTreeEmitsTransitions) {
    autoloop::robot::Costmap cm;
    ASSERT_TRUE(cm.Init(20, 20, 0.1, 0.0, 0.0).ok());
    // Vertical wall at x=1.0m (gx=10), y=0..1.4m (gy=0..14), gap at gy=15..19.
    for (int gy = 0; gy <= 14; ++gy) {
        ASSERT_TRUE(cm.SetCost(10, gy, autoloop::robot::Costmap::kLethal));
    }

    autoloop::robot::Planner planner;
    ASSERT_TRUE(planner.Init().ok());
    std::vector<autoloop::robot::Waypoint2D> path;
    ASSERT_TRUE(planner.ComputePath(cm, {0.2, 0.5}, {1.7, 0.5}, &path).ok());
    ASSERT_GT(path.size(), 10U);
    for (const auto& wp : path) {
        int gx = 0, gy = 0;
        ASSERT_TRUE(cm.WorldToGrid(wp.x, wp.y, &gx, &gy));
        EXPECT_FALSE(cm.IsLethal(gx, gy));
    }

    // BehaviorTree: Fallback executes recovery when primary navigation fails.
    autoloop::robot::BehaviorTree bt;
    ASSERT_TRUE(bt.Init().ok());
    auto root = std::make_shared<autoloop::robot::BtNode>();
    root->name = "NavigateRoot";
    root->kind = autoloop::robot::BtNode::Kind::kFallback;

    auto primary = std::make_shared<autoloop::robot::BtNode>();
    primary->name = "ComputePathToPose";
    primary->action = []() { return autoloop::robot::BtStatus::kFailure; };

    auto recovery = std::make_shared<autoloop::robot::BtNode>();
    recovery->name = "ClearCostmapRecovery";
    recovery->action = []() { return autoloop::robot::BtStatus::kSuccess; };

    root->children = {primary, recovery};
    bt.SetRoot(root);

    std::vector<autoloop::robot::BtTransitionEvent> events;
    EXPECT_EQ(bt.Tick(&events), autoloop::robot::BtStatus::kSuccess);
    ASSERT_EQ(events.size(), 3U);
    EXPECT_EQ(events[0].node_name, "ComputePathToPose");
    EXPECT_EQ(events[0].current, autoloop::robot::BtStatus::kFailure);
    EXPECT_EQ(events[1].node_name, "ClearCostmapRecovery");
    EXPECT_EQ(events[1].current, autoloop::robot::BtStatus::kSuccess);
}
