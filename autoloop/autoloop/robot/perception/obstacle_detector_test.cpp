/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/perception/obstacle_detector.hpp"

#include <gtest/gtest.h>

#include "robot/perception/semantic_segmenter.hpp"
#include "robot/perception/tracker.hpp"

TEST(Perception, DetectsClustersClassifiesSemanticsAndTracksMotion) {
    autoloop::robot::ObstacleDetector det;
    ASSERT_TRUE(det.Init(0.4, 3).ok());

    std::vector<std::pair<double, double>> pts = {
        // Cluster 1 near (1.0, 0.0)
        {1.0, 0.0}, {1.05, 0.05}, {0.95, -0.05},
        // Cluster 2 near (4.0, 1.0)
        {4.0, 1.0}, {4.1, 1.0}, {4.0, 1.1},
        // Single noise point (rejected by min_cluster_pts=3)
        {10.0, 10.0},
    };
    std::vector<autoloop::robot::DetectedObstacle> obs;
    ASSERT_TRUE(det.Detect(pts, &obs).ok());
    ASSERT_EQ(obs.size(), 2U);
    EXPECT_LT(obs[0].min_dist_m, obs[1].min_dist_m);

    autoloop::robot::Tracker tracker;
    ASSERT_TRUE(tracker.Init(0.8, 2, 1).ok());
    ASSERT_TRUE(tracker.Update(0.1, obs).ok());
    ASSERT_EQ(tracker.tracks().size(), 2U);
    EXPECT_FALSE(tracker.tracks()[0].confirmed);

    // Move cluster 1 by +0.1m in x over 0.1s (speed ~1.0 m/s).
    obs[0].cx += 0.1;
    obs[0].radius_m = 0.25;
    ASSERT_TRUE(tracker.Update(0.1, obs).ok());
    EXPECT_TRUE(tracker.tracks()[0].confirmed);
    EXPECT_GT(tracker.tracks()[0].vx, 0.1);

    autoloop::robot::SemanticSegmenter seg;
    ASSERT_TRUE(seg.Init().ok());
    const auto ped = seg.Classify(0.25, 1.2);
    EXPECT_EQ(ped.cls, autoloop::robot::SemanticClass::kPedestrianCandidate);
    const auto wall = seg.Classify(1.0, 0.0);
    EXPECT_EQ(wall.cls, autoloop::robot::SemanticClass::kStaticStructure);

    // Drop all detections for 2 steps -> tracks pruned cleanly.
    ASSERT_TRUE(tracker.Update(0.1, {}).ok());
    ASSERT_TRUE(tracker.Update(0.1, {}).ok());
    EXPECT_TRUE(tracker.tracks().empty());
}
