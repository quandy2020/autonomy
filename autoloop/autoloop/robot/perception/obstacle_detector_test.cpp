/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/perception/obstacle_detector.hpp"

#include <cmath>

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"
#include "robot/perception/semantic_segmenter.hpp"
#include "robot/perception/tracker.hpp"

TEST(Perception, DetectsClustersClassifiesSemanticsAndTracksMotion) {
    autoloop::robot::ObstacleDetector det;
    ASSERT_TRUE(det.Init(0.4, 3).ok());

    std::vector<automsgs::msgs::geometry_msgs::Point> pts = {
        autoloop::common::MakePoint(1.0, 0.0),
        autoloop::common::MakePoint(1.05, 0.05),
        autoloop::common::MakePoint(0.95, -0.05),
        autoloop::common::MakePoint(4.0, 1.0),
        autoloop::common::MakePoint(4.1, 1.0),
        autoloop::common::MakePoint(4.0, 1.1),
        autoloop::common::MakePoint(10.0, 10.0),
    };
    automsgs::msgs::vision_msgs::Detection2DArray obs;
    ASSERT_TRUE(det.Detect(pts, &obs).ok());
    ASSERT_EQ(obs.detections_size(), 2);
    const auto& p0 = obs.detections(0).bbox().center().position();
    const auto& p1 = obs.detections(1).bbox().center().position();
    EXPECT_LT(std::hypot(p0.x(), p0.y()), std::hypot(p1.x(), p1.y()));

    autoloop::robot::Tracker tracker;
    ASSERT_TRUE(tracker.Init(0.8, 2, 1).ok());
    ASSERT_TRUE(tracker.Update(0.1, obs).ok());
    ASSERT_EQ(tracker.tracks().size(), 2U);
    EXPECT_FALSE(tracker.tracks()[0].confirmed);

    // Move cluster 1 by +0.1m in x over 0.1s (speed ~1.0 m/s).
    auto* d0 = obs.mutable_detections(0)->mutable_bbox();
    d0->mutable_center()->mutable_position()->set_x(
        d0->center().position().x() + 0.1);
    d0->set_size_x(0.5);
    d0->set_size_y(0.5);
    ASSERT_TRUE(tracker.Update(0.1, obs).ok());
    EXPECT_TRUE(tracker.tracks()[0].confirmed);
    EXPECT_GT(tracker.tracks()[0].vx, 0.1);
    EXPECT_EQ(tracker.ConfirmedDetections().detections_size(), 2);

    autoloop::robot::SemanticSegmenter seg;
    ASSERT_TRUE(seg.Init().ok());
    const auto ped = seg.Classify(0.25, 1.2);
    EXPECT_EQ(ped.cls, autoloop::robot::SemanticClass::kPedestrianCandidate);
    const auto wall = seg.Classify(1.0, 0.0);
    EXPECT_EQ(wall.cls, autoloop::robot::SemanticClass::kStaticStructure);

    // Drop all detections for 2 steps -> tracks pruned cleanly.
    automsgs::msgs::vision_msgs::Detection2DArray empty;
    ASSERT_TRUE(tracker.Update(0.1, empty).ok());
    ASSERT_TRUE(tracker.Update(0.1, empty).ok());
    EXPECT_TRUE(tracker.tracks().empty());
}
