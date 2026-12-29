/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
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
#include "cloud/simulation/replay/kinematic_simulator.hpp"
#include "common/base/ed25519_util.hpp"
#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"
#include "robot/data_agent/snapshot_writer/snapshot_writer.hpp"
#include "robot/data_agent/uploader/uploader.hpp"
#include "robot/drivers/camera/camera_driver.hpp"
#include "robot/drivers/chassis/chassis_driver.hpp"
#include "robot/model_sync/model_sync.hpp"
#include "robot/navigation/controller/controller.hpp"
#include "robot/navigation/costmap/costmap.hpp"
#include "robot/navigation/planner/planner.hpp"

namespace {

std::string EncodeOdom(double x, double y, double yaw, double vx, double wz) {
    automsgs::msgs::nav_msgs::Odometry odom;
    auto* p = odom.mutable_pose()->mutable_pose()->mutable_pose()->mutable_position();
    p->set_x(x);
    p->set_y(y);
    auto* q = odom.mutable_pose()->mutable_pose()->mutable_pose()->mutable_orientation();
    q->set_w(std::cos(0.5 * yaw));
    q->set_z(std::sin(0.5 * yaw));
    odom.mutable_twist()->mutable_twist()->mutable_linear()->set_x(vx);
    odom.mutable_twist()->mutable_twist()->mutable_angular()->set_z(wz);
    return odom.SerializeAsString();
}

std::string EncodeTwist(double vx, double wz) {
    automsgs::msgs::geometry_msgs::Twist tw;
    tw.mutable_linear()->set_x(vx);
    tw.mutable_angular()->set_z(wz);
    return tw.SerializeAsString();
}

autoloop::robot::Sample MakeSample(const std::string& ch,
                                   const std::string& type, int64_t t,
                                   const std::string& body) {
    autoloop::robot::Sample s;
    s.channel = ch;
    s.message_type = type;
    s.payload = body;
    s.clock.set_mono_ns(t);
    s.clock.set_utc_ns(t);
    return s;
}

}  // namespace

TEST(ClosedLoopE2E, FullL0ToL6RobotCloudSignedOtaAndCanaryRollback) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_full_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    // L0: Plan path, run controller + chassis limiter, blur camera ROI with attestation.
    autoloop::robot::Costmap cm;
    ASSERT_TRUE(cm.Init(30, 30, 0.1, 0.0, 0.0).ok());
    autoloop::robot::Planner planner;
    ASSERT_TRUE(planner.Init().ok());
    std::vector<autoloop::robot::Waypoint2D> path;
    ASSERT_TRUE(planner.ComputePath(cm, {0.2, 0.2}, {2.0, 0.5}, &path).ok());

    autoloop::robot::Controller ctrl;
    ASSERT_TRUE(ctrl.Init().ok());
    std::vector<std::pair<double, double>> path_xy;
    for (const auto& wp : path) path_xy.emplace_back(wp.x, wp.y);
    autoloop::robot::ControlCmd cmd{};
    ASSERT_TRUE(ctrl.Compute({0.2, 0.2, 0.0}, path_xy, {}, &cmd).ok());

    autoloop::robot::ChassisDriver chassis;
    ASSERT_TRUE(chassis.Init().ok());
    autoloop::robot::Twist2D safe_cmd{};
    ASSERT_TRUE(chassis.ApplyCommand({cmd.vx, cmd.wz}, 0.1, &safe_cmd).ok());

    autoloop::robot::CameraFrame cam_frame;
    cam_frame.mono_ns = 100'000'000;
    cam_frame.width = 8;
    cam_frame.height = 8;
    cam_frame.channels = 3;
    cam_frame.pixels.assign(8 * 8 * 3, 120);
    cam_frame.pixels[0] = 250;
    autoloop::robot::DesensitizedFrameAttestation blur_att;
    ASSERT_TRUE(autoloop::robot::CameraDriver::DesensitizeRois(
                    &cam_frame, {{0, 0, 4, 4}}, 4, &blur_att)
                    .ok());

    // L1: Edge snapshot writer with real Protobuf Odometry & Twist payloads.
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
        MakeSample("/odom", "automsgs.msgs.nav_msgs.Odometry", 100'000'000,
                   EncodeOdom(0.2, 0.2, 0.0, safe_cmd.vx, safe_cmd.wz)),
        MakeSample("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist", 120'000'000,
                   EncodeTwist(safe_cmd.vx, safe_cmd.wz)),
        MakeSample("/odom", "automsgs.msgs.nav_msgs.Odometry", 200'000'000,
                   EncodeOdom(0.3, 0.22, 0.05, safe_cmd.vx, safe_cmd.wz)),
        MakeSample("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist", 220'000'000,
                   EncodeTwist(safe_cmd.vx, safe_cmd.wz)),
    };
    std::string ep_dir;
    ASSERT_TRUE(writer.Write(samples, trg, ver, &ep_dir).ok());

    // L1 -> L2: Real HTTP PUT upload to Cloud ingest server + SHA-256 verification.
    const std::string pub_root = (root / "cloud/published").string();
    const std::string ingest_root = (root / "cloud/http_inbox").string();
    std::string cloud_ep_dir = ep_dir;

#ifdef AUTOLOOP_WITH_CURL
    autoloop::cloud::HttpModelServer server;
    ASSERT_TRUE(server.Start(pub_root, "127.0.0.1", 0, ingest_root).ok());
    const std::string upload_base = "http://127.0.0.1:" +
                                    std::to_string(server.bound_port()) +
                                    "/episodes";
    autoloop::robot::Uploader http_uploader(upload_base);
    http_uploader.Enqueue({ep_dir, autoloop::robot::Priority::kP0, 0});
    ASSERT_TRUE(http_uploader.PumpOnce().ok());
    const auto ep_name = std::filesystem::path(ep_dir).filename().string();
    cloud_ep_dir = (std::filesystem::path(ingest_root) / ep_name).string();
#endif

    // L2: Validate + PrivacyGate cryptographic blur attestation + Dedup + Atomic Archive.
    autoloop::common::EpisodeSidecar sidecar;
    ASSERT_TRUE(
        autoloop::cloud::RecordReceiver::Validate(cloud_ep_dir, &sidecar).ok());

    autoloop::cloud::PrivacyGate pgate;
    autoloop::cloud::PrivacyMetadata pmeta;
    pmeta.contains_camera_frames = true;
    pmeta.desensitized = true;
    pmeta.face_blur_applied = true;
    pmeta.privacy_policy_version = "gdpr-2026.1";
    pmeta.expected_frame_sha256 = blur_att.blurred_sha256;
    pmeta.attestation_sha256 = blur_att.blurred_sha256;
    EXPECT_TRUE(pgate.Evaluate(pmeta).compliant);
    // Tampered attestation must fail closed.
    pmeta.attestation_sha256 = blur_att.raw_sha256;
    EXPECT_FALSE(pgate.Evaluate(pmeta).compliant);

    autoloop::cloud::Dedup dedup;
    ASSERT_TRUE(dedup.Init((root / "cloud/dedup.jsonl").string()).ok());
    ASSERT_TRUE(
        dedup.Record(sidecar.episode_id(), sidecar.content_sha256()).ok());
    EXPECT_FALSE(
        dedup.Record(sidecar.episode_id(), sidecar.content_sha256()).ok());

    autoloop::cloud::RecordReceiver recv((root / "cloud/archive").string());
    ASSERT_TRUE(recv.Ingest(cloud_ep_dir).ok());

    // L2 Conversion: MCAP -> LeRobot v2.1 with real decoded numeric observation.state & action.
    autoloop::cloud::Converter conv;
    ASSERT_TRUE(conv.Init().ok());
    const std::string lerobot_ep = (root / "cloud/lerobot_ep").string();
    ASSERT_TRUE(conv.ConvertEpisode(cloud_ep_dir, lerobot_ep).ok());
    std::string ep_jsonl;
    ASSERT_TRUE(autoloop::common::ReadFile(
        lerobot_ep + "/data/chunk-000/episode_000000.jsonl", &ep_jsonl));
    EXPECT_NE(ep_jsonl.find("\"observation.state\":["), std::string::npos);
    EXPECT_NE(ep_jsonl.find("\"action\":["), std::string::npos);

    // L3 Governance & Balanced Datasets.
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

    // L5 Closed-Loop Kinematic Simulation + Locked Regression Gate.
    autoloop::cloud::SimScenario sim_sc;
    sim_sc.scene_id = promoted[0].scene_id;
    sim_sc.goal_x = 2.0;
    sim_sc.goal_y = 0.0;
    autoloop::cloud::SimResult sim_res;
    ASSERT_TRUE(
        autoloop::cloud::KinematicSimulator::Run(
            sim_sc,
            [](const autoloop::cloud::SimState& s, double gx, double gy) {
                return std::make_pair(std::min(0.8, std::hypot(gx - s.x, gy - s.y)),
                                      0.0);
            },
            &sim_res)
            .ok());
    ASSERT_TRUE(sim_res.reached_goal && !sim_res.collided);

    autoloop::cloud::RegressionSet reg_set;
    ASSERT_TRUE(reg_set.Init().ok());
    ASSERT_TRUE(reg_set.AddScene({promoted[0].scene_id, promoted[0].seed, false})
                    .ok());
    ASSERT_TRUE(reg_set.AddScene({"baseline_ok_1", "100", true}).ok());
    reg_set.Lock();
    const auto reg_rep = reg_set.Evaluate(
        {{promoted[0].scene_id, sim_res.reached_goal && !sim_res.collided},
         {"baseline_ok_1", true}},
        0.0);
    EXPECT_TRUE(reg_rep.gate_passed);

    // L5 Asymmetric Ed25519 PKI Signed Publishing + HTTP OTA + Canary Auto-Rollback.
    autoloop::common::Ed25519KeyPair ota_kp;
    const bool use_ed25519 = autoloop::common::Ed25519Available() &&
                             autoloop::common::GenerateEd25519KeyPair(&ota_kp);
    const std::string signing_key = "fleet-ota-hmac-secret-2026";
    const std::string trained = (root / "cloud/trained_v2.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(trained, "policy_v2_weights_signed"));
    std::string model_sha;
    ASSERT_TRUE(autoloop::common::Sha256File(trained, &model_sha));

    autoloop::cloud::ModelRegistry reg;
    ASSERT_TRUE(reg.Init((root / "cloud/models.jsonl").string()).ok());
    ASSERT_TRUE(reg.Register({"v2.0", trained, model_sha, ds_res.dataset_id,
                              "deadbeef", "staging"})
                    .ok());
    ASSERT_TRUE(reg.Promote("v2.0").ok());
    ASSERT_TRUE(reg.Save().ok());

    autoloop::cloud::ModelPublisher pub;
    ASSERT_TRUE(pub.Init().ok());
    autoloop::cloud::PublishRequest preq;
    preq.version = "v2.0";
    preq.src_artifact = trained;
    preq.expected_sha256 = model_sha;
    preq.dataset_id = ds_res.dataset_id;
    preq.publish_root = pub_root;
    if (use_ed25519) {
        preq.ed25519_private_key_hex = ota_kp.private_key_hex;
    } else {
        preq.signing_key = signing_key;
    }
    preq.safety_ok = true;
    preq.regression_ok = reg_rep.gate_passed;
    preq.replay_ok = sim_res.reached_goal && !sim_res.collided;
    std::string signature;
    ASSERT_TRUE(pub.Publish(preq, nullptr, &signature).ok());
    ASSERT_EQ(signature.size(), use_ed25519 ? 128U : 64U);

    autoloop::robot::ModelSync sync((root / "robot_reg").string(),
                                    (root / "robot_cache").string());
    const std::string v1_bin = (root / "cloud/v1.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(v1_bin, "policy_v1_weights"));
    std::string v1_sha;
    ASSERT_TRUE(autoloop::common::Sha256File(v1_bin, &v1_sha));
    ASSERT_TRUE(sync.SyncVerified(v1_bin, "v1.0", v1_sha).ok());

#ifdef AUTOLOOP_WITH_CURL
    const std::string model_url = "http://127.0.0.1:" +
                                  std::to_string(server.bound_port()) +
                                  "/models/v2.0/model.bin";
    if (use_ed25519) {
        // Fail-closed: tampered Ed25519 signature MUST be rejected using robot public key.
        EXPECT_FALSE(sync.SyncEd25519(model_url, "v2.0", model_sha,
                                      ds_res.dataset_id,
                                      "0" + signature.substr(1),
                                      ota_kp.public_key_hex)
                         .ok());
        EXPECT_EQ(sync.Current(), "v1.0");
        ASSERT_TRUE(sync.SyncEd25519(model_url, "v2.0", model_sha,
                                     ds_res.dataset_id, signature,
                                     ota_kp.public_key_hex)
                        .ok());
    } else {
        EXPECT_FALSE(sync.SyncAuthenticated(model_url, "v2.0", model_sha,
                                            ds_res.dataset_id,
                                            "0" + signature.substr(1),
                                            signing_key)
                         .ok());
        ASSERT_TRUE(sync.SyncAuthenticated(model_url, "v2.0", model_sha,
                                           ds_res.dataset_id, signature,
                                           signing_key)
                        .ok());
    }
    server.Stop();
#else
    if (use_ed25519) {
        ASSERT_TRUE(sync.SyncEd25519(pub_root + "/v2.0/model.bin", "v2.0",
                                     model_sha, ds_res.dataset_id, signature,
                                     ota_kp.public_key_hex)
                        .ok());
    } else {
        ASSERT_TRUE(sync.SyncAuthenticated(pub_root + "/v2.0/model.bin", "v2.0",
                                           model_sha, ds_res.dataset_id,
                                           signature, signing_key)
                        .ok());
    }
#endif
    EXPECT_EQ(sync.Current(), "v2.0");

    // Canary circuit breaker trips -> automatic rollback to v1.0.
    autoloop::cloud::CanaryRolloutController rollout;
    ASSERT_TRUE(rollout.Start("v2.0", "v1.0").ok());
    ASSERT_EQ(rollout.Evaluate({25, 0.01, 0.0, 0.01, 0.99}).stage,
              autoloop::cloud::RolloutStage::kCanary5);
    const auto trip = rollout.Evaluate({10, 0.01, 0.05, 0.0, 0.99});
    ASSERT_TRUE(trip.rollback_triggered);
    ASSERT_TRUE(sync.Rollback().ok());
    EXPECT_EQ(sync.Current(), "v1.0");
    std::filesystem::remove_all(root);
}
