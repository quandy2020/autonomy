/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include <filesystem>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "cloud/conversion/mcap_to_lerobot/converter.hpp"
#include "cloud/datasets/lerobot_builder/dataset_builder.hpp"
#include "cloud/datasets/regression_set/regression_set.hpp"
#include "cloud/governance/auto_label/auto_labeler.hpp"
#include "cloud/governance/auto_label/hard_example_miner.hpp"
#include "cloud/governance/metadata_store/metadata_store.hpp"
#include "cloud/ingestion/dedup/dedup.hpp"
#include "cloud/ingestion/record_receiver/privacy_gate.hpp"
#include "cloud/ingestion/record_receiver/record_receiver.hpp"
#include "cloud/publishing/model_publisher/canary_rollout.hpp"
#include "cloud/publishing/model_publisher/http_model_server.hpp"
#include "cloud/publishing/model_publisher/model_publisher.hpp"
#include "cloud/publishing/model_registry/model_registry.hpp"
#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"
#include "robot/data_agent/snapshot_writer/snapshot_writer.hpp"
#include "robot/model_sync/model_sync.hpp"

namespace {

autoloop::robot::Sample MakeSample(const std::string& ch, int64_t t,
                                   const std::string& body) {
    autoloop::robot::Sample s;
    s.channel = ch;
    s.message_type = "test.Msg";
    s.payload = body;
    s.clock.set_mono_ns(t);
    s.clock.set_utc_ns(t);
    return s;
}

}  // namespace

TEST(ClosedLoopE2E, FullRobotToCloudToRobotFlywheel) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_full_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    // 1. Robot edge: write admitted episode snapshot (snapshot.mcap + sidecar.pb + sha256).
    autoloop::robot::SnapshotWriter writer(
        {(root / "robot_records").string(), "robot_e2e_1"});
    autoloop::robot::TriggerEvent trg;
    trg.kind = autoloop::robot::TriggerKind::kTaskFail;
    trg.priority = autoloop::robot::Priority::kP0;
    trg.mono_ns = 200'000'000;

    autoloop::robot::VersionCheck ver;
    ver.admitted = true;
    ver.tuple.set_policy_version("policy_v1");
    ver.tuple.set_env_version("office_v1");
    ver.tuple.set_git_sha("deadbeef");
    ver.tuple.set_seed("42");

    std::vector<autoloop::robot::Sample> samples = {
        MakeSample("/odom", 100'000'000, "odom_t1"),
        MakeSample("/cmd_vel", 120'000'000, "cmd_t1"),
        MakeSample("/odom", 200'000'000, "odom_t2"),
        MakeSample("/cmd_vel", 220'000'000, "cmd_t2"),
    };
    std::string ep_dir;
    ASSERT_TRUE(writer.Write(samples, trg, ver, &ep_dir).ok());

    // 2. Cloud ingestion: Validate + PrivacyGate + Dedup + Atomic Archive.
    autoloop::common::EpisodeSidecar sidecar;
    ASSERT_TRUE(
        autoloop::cloud::RecordReceiver::Validate(ep_dir, &sidecar).ok());

    autoloop::cloud::PrivacyGate pgate;
    autoloop::cloud::PrivacyMetadata pmeta;
    pmeta.contains_camera_frames = false;
    EXPECT_TRUE(pgate.Evaluate(pmeta).compliant);

    autoloop::cloud::Dedup dedup;
    ASSERT_TRUE(dedup.Init((root / "cloud/dedup.jsonl").string()).ok());
    ASSERT_TRUE(
        dedup.Record(sidecar.episode_id(), sidecar.content_sha256()).ok());
    EXPECT_FALSE(
        dedup.Record(sidecar.episode_id(), sidecar.content_sha256()).ok());

    autoloop::cloud::RecordReceiver recv((root / "cloud/archive").string());
    ASSERT_TRUE(recv.Ingest(ep_dir).ok());

    // 3. Cloud conversion: MCAP -> LeRobot v2.1 with strict causal alignment.
    autoloop::cloud::Converter conv;
    ASSERT_TRUE(conv.Init().ok());
    const std::string lerobot_ep = (root / "cloud/lerobot_ep").string();
    ASSERT_TRUE(conv.ConvertEpisode(ep_dir, lerobot_ep).ok());
    EXPECT_TRUE(std::filesystem::exists(lerobot_ep + "/meta/info.json"));

    // 4. Governance: SQLite MetadataStore + AutoLabeler + HardExampleMiner.
    autoloop::cloud::MetadataStore store;
    ASSERT_TRUE(store.Init((root / "cloud/meta.db").string()).ok());
    ASSERT_TRUE(store.Put(sidecar).ok());
    EXPECT_EQ(store.QueryAdmitted().size(), 1U);

    autoloop::cloud::AutoLabeler labeler;
    ASSERT_TRUE(labeler.Init().ok());
    const auto lbl = labeler.Label(sidecar);
    EXPECT_EQ(lbl.pool, "failure_pool");
    EXPECT_TRUE(lbl.needs_human_review);

    autoloop::cloud::HardExampleMiner miner;
    const auto promoted = miner.PromoteToRegression(
        {{sidecar.episode_id(), "corridor", "42", 0, 0.8, 0.9, true}});
    ASSERT_EQ(promoted.size(), 1U);

    // 5. Datasets: Multi-episode DatasetBuilder + locked RegressionSet gate.
    autoloop::cloud::DatasetBuilder ds_builder;
    ASSERT_TRUE(ds_builder.Init().ok());
    autoloop::cloud::DatasetBuildResult ds_res;
    autoloop::cloud::DatasetBalancePolicy bal;
    bal.min_episodes = 2;
    bal.max_single_robot_share = 0.6;
    ASSERT_TRUE(
        ds_builder
            .Build(
                "ds_v2", (root / "cloud/dataset_v2").string(),
                {
                    {sidecar.episode_id(), "robot_e2e_1",
                     sidecar.content_sha256(), 2, "nav", true},
                    {"ep_peer_2", "robot_e2e_2", "peer_sha_2", 4, "nav", true},
                },
                10.0, &ds_res, bal)
            .ok());
    EXPECT_EQ(ds_res.unique_robots, 2U);

    autoloop::cloud::RegressionSet reg_set;
    ASSERT_TRUE(reg_set.Init().ok());
    ASSERT_TRUE(reg_set.AddScene({promoted[0].scene_id, promoted[0].seed, false})
                    .ok());
    ASSERT_TRUE(reg_set.AddScene({"baseline_ok_1", "100", true}).ok());
    reg_set.Lock();
    const auto reg_rep =
        reg_set.Evaluate({{promoted[0].scene_id, true}, {"baseline_ok_1", true}},
                         0.0);
    EXPECT_TRUE(reg_rep.gate_passed);
    EXPECT_EQ(reg_rep.improved, 1U);

    // 6. Publishing + HTTP delivery + Robot ModelSync + Canary auto-rollback.
    const std::string trained = (root / "cloud/trained_v2.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(trained, "policy_v2_weights"));
    std::string model_sha;
    ASSERT_TRUE(autoloop::common::Sha256File(trained, &model_sha));

    autoloop::cloud::ModelRegistry reg;
    ASSERT_TRUE(reg.Init((root / "cloud/models.jsonl").string()).ok());
    ASSERT_TRUE(reg.Register({"v2.0", trained, model_sha, ds_res.dataset_id,
                              "deadbeef", "staging"})
                    .ok());
    ASSERT_TRUE(reg.Promote("v2.0").ok());
    ASSERT_TRUE(reg.Save().ok());

    const std::string pub_root = (root / "cloud/published").string();
    autoloop::cloud::ModelPublisher pub;
    ASSERT_TRUE(pub.Init().ok());
    autoloop::cloud::PublishRequest preq;
    preq.version = "v2.0";
    preq.src_artifact = trained;
    preq.expected_sha256 = model_sha;
    preq.dataset_id = ds_res.dataset_id;
    preq.publish_root = pub_root;
    preq.safety_ok = true;
    preq.regression_ok = reg_rep.gate_passed;
    preq.replay_ok = true;
    ASSERT_TRUE(pub.Publish(preq).ok());

    autoloop::robot::ModelSync sync((root / "robot_reg").string(),
                                    (root / "robot_cache").string());
    // Seed v1.0 baseline first so rollback has a target.
    const std::string v1_bin = (root / "cloud/v1.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(v1_bin, "policy_v1_weights"));
    std::string v1_sha;
    ASSERT_TRUE(autoloop::common::Sha256File(v1_bin, &v1_sha));
    ASSERT_TRUE(sync.SyncVerified(v1_bin, "v1.0", v1_sha).ok());

#ifdef AUTOLOOP_WITH_CURL
    autoloop::cloud::HttpModelServer server;
    ASSERT_TRUE(server.Start(pub_root, "127.0.0.1", 0).ok());
    const std::string url = "http://127.0.0.1:" +
                            std::to_string(server.bound_port()) +
                            "/models/v2.0/model.bin";
    ASSERT_TRUE(sync.SyncVerified(url, "v2.0", model_sha).ok());
    server.Stop();
#else
    ASSERT_TRUE(
        sync.SyncVerified(pub_root + "/v2.0/model.bin", "v2.0", model_sha).ok());
#endif
    EXPECT_EQ(sync.Current(), "v2.0");

    // Simulate Canary circuit breaker tripping -> robot rolls back to v1.0!
    autoloop::cloud::CanaryRolloutController rollout;
    ASSERT_TRUE(rollout.Start("v2.0", "v1.0").ok());
    ASSERT_EQ(rollout.Evaluate({25, 0.01, 0.0, 0.01, 0.99}).stage,
              autoloop::cloud::RolloutStage::kCanary5);
    const auto trip = rollout.Evaluate({10, 0.01, 0.05, 0.0, 0.99});
    ASSERT_TRUE(trip.rollback_triggered);
    ASSERT_TRUE(sync.Rollback().ok());
    EXPECT_EQ(sync.Current(), "v1.0");
}
