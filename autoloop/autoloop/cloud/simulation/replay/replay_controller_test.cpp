/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/simulation/replay/replay_controller.hpp"

#include <cmath>

#include <gtest/gtest.h>

#include "cloud/simulation/replay/kinematic_simulator.hpp"

TEST(ReplayController, RunsDeterministicBatchAndSummarizes) {
    autoloop::cloud::ReplayController rc;
    ASSERT_TRUE(rc.Init().ok());

    autoloop::cloud::ReplayBatchSummary summary;
    ASSERT_TRUE(
        rc.RunBatch({"s1", "s2", "s3", "s4"},
                    [](const std::string& id) { return id != "s3"; }, &summary)
            .ok());
    EXPECT_EQ(summary.total, 4U);
    EXPECT_EQ(summary.passed, 3U);
    EXPECT_EQ(summary.failed, 1U);
    EXPECT_DOUBLE_EQ(summary.pass_rate, 0.75);
    EXPECT_FALSE(summary.outcomes.at("s3"));
}

TEST(KinematicSimulator, ClosedLoopGoalConvergenceCollisionAndActuatorDelay) {
    auto proportional_policy = [](const autoloop::cloud::SimState& st,
                                  double gx, double gy) {
        const double dx = gx - st.x;
        const double dy = gy - st.y;
        const double dist = std::hypot(dx, dy);
        double err = std::atan2(dy, dx) - st.yaw;
        while (err > 3.14159265358979323846) err -= 6.28318530717958647692;
        while (err < -3.14159265358979323846) err += 6.28318530717958647692;
        return std::make_pair(std::min(0.8, dist), 1.5 * err);
    };

    // 1. Clean corridor with 2-step actuator delay reaches goal without collision.
    autoloop::cloud::SimScenario ok_scene;
    ok_scene.scene_id = "corridor_delay";
    ok_scene.goal_x = 3.0;
    ok_scene.goal_y = 0.5;
    ok_scene.actuator_delay_steps = 2;
    ok_scene.obstacles = {{1.5, -1.5, 0.3}};

    autoloop::cloud::SimResult ok_res;
    ASSERT_TRUE(
        autoloop::cloud::KinematicSimulator::Run(ok_scene, proportional_policy,
                                                 &ok_res)
            .ok());
    EXPECT_TRUE(ok_res.reached_goal);
    EXPECT_FALSE(ok_res.collided);
    EXPECT_GT(ok_res.min_obstacle_clearance_m, 0.5);

    // 2. Obstacle directly on straight path triggers collision detection.
    autoloop::cloud::SimScenario hit_scene;
    hit_scene.scene_id = "blocked_corridor";
    hit_scene.goal_x = 3.0;
    hit_scene.goal_y = 0.0;
    hit_scene.obstacles = {{1.2, 0.0, 0.4}};

    autoloop::cloud::SimResult hit_res;
    ASSERT_TRUE(
        autoloop::cloud::KinematicSimulator::Run(hit_scene, proportional_policy,
                                                 &hit_res)
            .ok());
    EXPECT_TRUE(hit_res.collided);
    EXPECT_FALSE(hit_res.reached_goal);
}
