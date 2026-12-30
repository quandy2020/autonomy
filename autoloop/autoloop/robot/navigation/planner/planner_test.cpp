/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/navigation/planner/planner.hpp"

#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"
#include "robot/navigation/planner/behavior_tree.hpp"

TEST(Planner, AstarNavigatesAroundWallAndBehaviorTreeEmitsTransitions) {
    autoloop::robot::Costmap cm;
    ASSERT_TRUE(cm.Init(20, 20, 0.1, 0.0, 0.0).ok());
    // Vertical wall at x=1.0m (gx=10), y=0..1.4m (gy=0..14), gap at gy=15..19.
    for (int gy = 0; gy <= 14; ++gy) {
        ASSERT_TRUE(cm.SetCost(10, gy, autoloop::robot::Costmap::kLethal));
    }

    // Verify automsgs::msgs::nav_msgs::Costmap roundtrip.
    const auto cm_msg = cm.ToAutomsgsCostmap();
    autoloop::robot::Costmap cm_roundtrip;
    ASSERT_TRUE(cm_roundtrip.FromAutomsgsCostmap(cm_msg).ok());
    EXPECT_EQ(cm_roundtrip.GetCost(10, 5), autoloop::robot::Costmap::kLethal);

    autoloop::robot::Planner planner;
    ASSERT_TRUE(planner.Init().ok());
    automsgs::msgs::nav_msgs::Path path;
    ASSERT_TRUE(planner
                    .ComputePath(cm_roundtrip,
                                 autoloop::common::MakePoint(0.2, 0.5),
                                 autoloop::common::MakePoint(1.7, 0.5), &path)
                    .ok());
    ASSERT_GT(path.poses_size(), 10);
    for (int i = 0; i < path.poses_size(); ++i) {
        const auto& wp = path.poses(i).pose().position();
        int gx = 0, gy = 0;
        ASSERT_TRUE(cm.WorldToGrid(wp.x(), wp.y(), &gx, &gy));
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

    automsgs::msgs::nav_msgs::BehaviorTreeLog log;
    EXPECT_EQ(bt.Tick(&log), autoloop::robot::BtStatus::kSuccess);
    ASSERT_EQ(log.event_log_size(), 3);
    EXPECT_EQ(log.event_log(0).node_name(), "ComputePathToPose");
    EXPECT_EQ(log.event_log(0).current_status(), "FAILURE");
    EXPECT_EQ(log.event_log(1).node_name(), "ClearCostmapRecovery");
    EXPECT_EQ(log.event_log(1).current_status(), "SUCCESS");
}
