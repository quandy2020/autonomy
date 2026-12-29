/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/publishing/model_publisher/canary_rollout.hpp"
#include "cloud/publishing/model_publisher/http_model_server.hpp"
#include "cloud/publishing/model_publisher/model_publisher.hpp"
#include "robot/model_sync/model_sync.hpp"

#include <filesystem>

#include <gtest/gtest.h>

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

TEST(ModelPublisher, EnforcesGateAndSha256) {
    const auto dir =
        std::filesystem::temp_directory_path() / "autoloop_pub_test";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const std::string src = (dir / "src.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(src, "model_weights_v1"));
    std::string sha;
    ASSERT_TRUE(autoloop::common::Sha256File(src, &sha));

    autoloop::cloud::ModelPublisher pub;
    ASSERT_TRUE(pub.Init().ok());

    autoloop::cloud::PublishRequest req;
    req.version = "v1.0.0";
    req.src_artifact = src;
    req.expected_sha256 = sha;
    req.dataset_id = "ds1";
    req.publish_root = (dir / "out").string();
    req.safety_ok = true;
    req.regression_ok = false;
    req.replay_ok = true;
    EXPECT_FALSE(pub.Publish(req).ok());

    req.regression_ok = true;
    std::string out_bin;
    ASSERT_TRUE(pub.Publish(req, &out_bin).ok());
    EXPECT_TRUE(std::filesystem::exists(out_bin));
    EXPECT_TRUE(std::filesystem::exists(dir / "out" / "v1.0.0" / "manifest.json"));
}

TEST(CanaryRollout, AdvancesStagesAndAutoRollsBackOnSafetyBreach) {
    autoloop::cloud::CanaryRolloutController ctrl;
    ASSERT_TRUE(ctrl.Start("v2.0", "v1.0").ok());
    EXPECT_EQ(ctrl.stage(), autoloop::cloud::RolloutStage::kShadow);
    EXPECT_EQ(ctrl.active_version(), "v1.0");

    // Hold when below min_episodes.
    auto d0 = ctrl.Evaluate({5, 0.0, 0.0, 0.0, 0.99});
    EXPECT_EQ(d0.stage, autoloop::cloud::RolloutStage::kShadow);

    // Advance Shadow -> Canary 5% -> Staged 25%.
    auto d1 = ctrl.Evaluate({25, 0.01, 0.0, 0.01, 0.98});
    EXPECT_EQ(d1.stage, autoloop::cloud::RolloutStage::kCanary5);
    EXPECT_EQ(d1.traffic_percent, 5);
    EXPECT_EQ(d1.active_version, "v2.0");

    // Safety breach (mpd > 0) trips circuit breaker immediately.
    auto d2 = ctrl.Evaluate({10, 0.01, 0.02, 0.0, 0.98});
    EXPECT_TRUE(d2.rollback_triggered);
    EXPECT_EQ(d2.stage, autoloop::cloud::RolloutStage::kRolledBack);
    EXPECT_EQ(d2.active_version, "v1.0");
}

#ifdef AUTOLOOP_WITH_CURL
TEST(HttpModelDelivery, EndToEndCloudPublishToRobotModelSyncOverHttp) {
    const auto dir =
        std::filesystem::temp_directory_path() / "autoloop_http_e2e";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);

    const std::string src = (dir / "trained.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(src, "real_policy_weights_v2"));
    std::string sha;
    ASSERT_TRUE(autoloop::common::Sha256File(src, &sha));

    const std::string pub_root = (dir / "published").string();
    autoloop::cloud::ModelPublisher pub;
    ASSERT_TRUE(pub.Init().ok());
    autoloop::cloud::PublishRequest req;
    req.version = "v2.0.0";
    req.src_artifact = src;
    req.expected_sha256 = sha;
    req.dataset_id = "ds_http";
    req.publish_root = pub_root;
    req.safety_ok = true;
    req.regression_ok = true;
    req.replay_ok = true;
    ASSERT_TRUE(pub.Publish(req).ok());

    autoloop::cloud::HttpModelServer server;
    ASSERT_TRUE(server.Start(pub_root, "127.0.0.1", 0).ok());
    ASSERT_GT(server.bound_port(), 0U);

    const std::string url = "http://127.0.0.1:" +
                            std::to_string(server.bound_port()) +
                            "/models/v2.0.0/model.bin";
    autoloop::robot::ModelSync sync((dir / "robot_reg").string(),
                                    (dir / "robot_cache").string());
    ASSERT_TRUE(sync.SyncVerified(url, "v2.0.0", sha).ok());
    EXPECT_EQ(sync.Current(), "v2.0.0");

    // Wrong SHA over HTTP must be rejected and leave v2.0.0 intact.
    EXPECT_FALSE(sync.SyncVerified(url, "v2.0.1", "bad_sha").ok());
    EXPECT_EQ(sync.Current(), "v2.0.0");
    server.Stop();
}
#endif
