/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "automsgs/msgs/sensor_msgs/image.pb.h"
#include "automsgs/msgs/sensor_msgs/imu.pb.h"
#include "automsgs/msgs/sensor_msgs/laser_scan.pb.h"
#include "cloud/conversion/mcap_to_lerobot/converter.hpp"
#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"
#include "cloud/conversion/mcap_to_lerobot/video_encoder.hpp"
#include "cloud/datasets/lerobot_builder/dataset_builder.hpp"
#include "cloud/datasets/regression_set/regression_set.hpp"
#include "cloud/governance/auto_label/auto_labeler.hpp"
#include "cloud/governance/auto_label/hard_example_miner.hpp"
#include "cloud/governance/metadata_store/metadata_store.hpp"
#include "cloud/ingestion/dedup/dedup.hpp"
#include "cloud/ingestion/record_receiver/object_store.hpp"
#include "cloud/ingestion/record_receiver/privacy_gate.hpp"
#include "cloud/ingestion/record_receiver/record_receiver.hpp"
#include "cloud/pipeline_service.hpp"
#include "cloud/publishing/model_publisher/canary_rollout.hpp"
#include "cloud/publishing/model_publisher/http_model_server.hpp"
#include "cloud/publishing/model_publisher/model_publisher.hpp"
#include "cloud/publishing/model_registry/model_registry.hpp"
#include "cloud/simulation/replay/kinematic_simulator.hpp"
#include "common/base/automsgs_util.hpp"
#include "common/base/ed25519_util.hpp"
#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"
#include "robot/data_agent/snapshot_writer/snapshot_writer.hpp"
#include "robot/data_agent/trigger_manager/trigger_campaign.hpp"
#include "robot/data_agent/uploader/uploader.hpp"
#include "robot/recorder/upload.hpp"
#ifdef AUTOLOOP_WITH_CURL
#include <curl/curl.h>
#endif
#include "robot/drivers/camera/camera_driver.hpp"
#include "robot/drivers/chassis/chassis_driver.hpp"
#include "robot/model_sync/model_fetcher.hpp"
#include "robot/model_sync/model_sync.hpp"
#include "robot/navigation/controller/controller.hpp"
#include "robot/navigation/costmap/costmap.hpp"
#include "robot/navigation/planner/planner.hpp"
#include "robot/recorder/recorder.hpp"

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

    // L0: Plan automsgs Path -> Controller -> Chassis Twist -> Camera Image ROI blur.
    autoloop::robot::Costmap cm;
    ASSERT_TRUE(cm.Init(30, 30, 0.1, 0.0, 0.0).ok());
    autoloop::robot::Planner planner;
    ASSERT_TRUE(planner.Init().ok());
    automsgs::msgs::nav_msgs::Path path;
    ASSERT_TRUE(planner
                    .ComputePath(cm, autoloop::common::MakePoint(0.2, 0.2),
                                 autoloop::common::MakePoint(2.0, 0.5), &path)
                    .ok());

    autoloop::robot::Controller ctrl;
    ASSERT_TRUE(ctrl.Init().ok());
    automsgs::msgs::geometry_msgs::Twist cmd;
    ASSERT_TRUE(
        ctrl.Compute(autoloop::common::MakePose2D(0.2, 0.2, 0.0), path, {},
                     &cmd)
            .ok());

    autoloop::robot::ChassisDriver chassis;
    ASSERT_TRUE(chassis.Init().ok());
    automsgs::msgs::geometry_msgs::Twist safe_cmd;
    ASSERT_TRUE(chassis.ApplyCommand(cmd, 0.1, &safe_cmd).ok());

    automsgs::msgs::sensor_msgs::Image cam_frame;
    autoloop::common::SetHeaderStampNs(cam_frame.mutable_header(), 100'000'000,
                                       "camera");
    cam_frame.set_width(8);
    cam_frame.set_height(8);
    cam_frame.set_encoding("rgb8");
    cam_frame.set_step(8 * 3);
    std::string cam_bytes(8 * 8 * 3, static_cast<char>(120));
    cam_bytes[0] = static_cast<char>(250);
    cam_frame.set_data(cam_bytes);
    automsgs::msgs::sensor_msgs::RegionOfInterest cam_roi;
    cam_roi.set_x_offset(0);
    cam_roi.set_y_offset(0);
    cam_roi.set_width(4);
    cam_roi.set_height(4);
    autoloop::robot::DesensitizedFrameAttestation blur_att;
    ASSERT_TRUE(autoloop::robot::CameraDriver::DesensitizeRois(
                    &cam_frame, {cam_roi}, 4, &blur_att)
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
                   EncodeOdom(0.2, 0.2, 0.0, safe_cmd.linear().x(),
                              safe_cmd.angular().z())),
        MakeSample("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist", 120'000'000,
                   EncodeTwist(safe_cmd.linear().x(), safe_cmd.angular().z())),
        MakeSample("/odom", "automsgs.msgs.nav_msgs.Odometry", 200'000'000,
                   EncodeOdom(0.3, 0.22, 0.05, safe_cmd.linear().x(),
                              safe_cmd.angular().z())),
        MakeSample("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist", 220'000'000,
                   EncodeTwist(safe_cmd.linear().x(), safe_cmd.angular().z())),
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

    // L5 Closed-Loop Kinematic Simulation + Locked Regression Gate (automsgs native).
    autoloop::cloud::SimScenario sim_sc;
    sim_sc.scene_id = promoted[0].scene_id;
    sim_sc.goal = autoloop::common::MakePoint(2.0, 0.0);
    autoloop::cloud::SimResult sim_res;
    ASSERT_TRUE(
        autoloop::cloud::KinematicSimulator::Run(
            sim_sc,
            [](const automsgs::msgs::nav_msgs::Odometry& s,
               const automsgs::msgs::geometry_msgs::Point& g) {
                const auto& p = s.pose().pose().pose().position();
                return autoloop::common::MakeTwist(
                    std::min(0.8, std::hypot(g.x() - p.x(), g.y() - p.y())),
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
    const std::string bad_sig =
        (signature[0] == '0' ? "1" : "0") + signature.substr(1);
    if (use_ed25519) {
        // Fail-closed: tampered Ed25519 signature MUST be rejected using robot public key.
        EXPECT_FALSE(sync.SyncEd25519(model_url, "v2.0", model_sha,
                                      ds_res.dataset_id, bad_sig,
                                      ota_kp.public_key_hex)
                         .ok());
        EXPECT_EQ(sync.Current(), "v1.0");
        ASSERT_TRUE(sync.SyncEd25519(model_url, "v2.0", model_sha,
                                     ds_res.dataset_id, signature,
                                     ota_kp.public_key_hex)
                        .ok());
    } else {
        EXPECT_FALSE(sync.SyncAuthenticated(model_url, "v2.0", model_sha,
                                            ds_res.dataset_id, bad_sig,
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

TEST(ClosedLoopE2E, RecorderZstdMcapToCloudMultiModalL2AndPrivacyGate) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_l2_recorder_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    // 1. Edge autoloop.recorder writes Standard MCAP + Zstd Chunk (0x06) + sidecar + manifest.
    autoloop::robot::recorder::proto::RecorderOptions ropts;
    ropts.set_output_dir((root / "edge_records").string());
    ropts.set_policy_version("policy_v3");
    ropts.set_env_version("warehouse_v2");
    ropts.set_git_sha("cafe1234");
    ropts.set_seed("7");
    ropts.set_robot_id("robot_l2_1");
    ropts.set_require_version_tuple(true);
    ropts.set_compress_mcap(true);

    autoloop::robot::recorder::Recorder rec;
    ASSERT_TRUE(rec.Configure(ropts));

    auto PushRec = [&](const std::string& ch, const std::string& type,
                       int64_t t_ns, const std::string& payload,
                       uint16_t flags = 0) {
        autoloop::robot::recorder::Sample s;
        s.channel = ch;
        s.message_type = type;
        s.payload = payload;
        s.clock.set_monotonic_ns(t_ns);
        s.clock.set_wall_utc_ns(t_ns);
        s.flags = flags;
        rec.HandleSample(std::move(s));
    };

    // Open an episode via /goal_pose (matches real navigation task start).
    PushRec("/goal_pose", "automsgs.msgs.geometry_msgs.PoseStamped",
            50'000'000LL, "goal", autoloop::robot::recorder::kSampleGoal);

    auto MakeImu = [](double ax, double gz) {
        automsgs::msgs::sensor_msgs::Imu imu;
        imu.mutable_linear_acceleration()->set_x(ax);
        imu.mutable_linear_acceleration()->set_z(9.81);
        imu.mutable_angular_velocity()->set_z(gz);
        return imu.SerializeAsString();
    };
    auto MakeScan = [](float r) {
        automsgs::msgs::sensor_msgs::LaserScan scan;
        scan.set_angle_min(-1.0f);
        scan.set_angle_max(1.0f);
        scan.set_angle_increment(0.5f);
        scan.set_range_min(0.1f);
        scan.set_range_max(20.0f);
        for (int i = 0; i < 5; ++i) scan.add_ranges(r + 0.1f * i);
        return scan.SerializeAsString();
    };
    auto MakeImg = [](uint8_t base) {
        automsgs::msgs::sensor_msgs::Image img;
        img.set_width(32);
        img.set_height(32);
        img.set_encoding("rgb8");
        img.set_step(32 * 3);
        std::string px(32 * 32 * 3, static_cast<char>(base));
        img.set_data(std::move(px));
        return img.SerializeAsString();
    };

    for (int i = 0; i < 4; ++i) {
        const int64_t t = (i + 1) * 100'000'000LL;
        PushRec("/odom", "automsgs.msgs.nav_msgs.Odometry", t,
                EncodeOdom(0.2 * i, 0.0, 0.0, 0.5, 0.0),
                autoloop::robot::recorder::kSampleOdom);
        PushRec("/imu", "automsgs.msgs.sensor_msgs.Imu", t + 5'000'000LL,
                MakeImu(0.1, 0.02));
        PushRec("/scan", "automsgs.msgs.sensor_msgs.LaserScan", t + 10'000'000LL,
                MakeScan(2.5f));
        PushRec("/camera/image_raw", "automsgs.msgs.sensor_msgs.Image",
                t + 15'000'000LL, MakeImg(static_cast<uint8_t>(40 + i * 30)));
        PushRec("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist",
                t + 20'000'000LL, EncodeTwist(0.5, 0.05 * i),
                autoloop::robot::recorder::kSampleCmdVel);
    }
    rec.Shutdown();

    ASSERT_EQ(rec.episode_count(), 1U);
    const std::string mcap_file = rec.last_path();
    ASSERT_TRUE(std::filesystem::exists(mcap_file));

    // 2. L2 RecordReceiver validates autoloop.recorder layout (.mcap + .sidecar.pb + .manifest.json).
    autoloop::common::EpisodeSidecar validated;
    std::string resolved_mcap;
    ASSERT_TRUE(autoloop::cloud::RecordReceiver::Validate(
                    mcap_file, &validated, &resolved_mcap)
                    .ok());
    EXPECT_EQ(validated.robot_id(), "robot_l2_1");
    EXPECT_EQ(validated.version().policy_version(), "policy_v3");
    EXPECT_EQ(validated.content_sha256().size(), 64U);
    EXPECT_EQ(resolved_mcap, mcap_file);

    // 3. L2 Converter enforces PrivacyGate fail-closed on camera episodes!
    autoloop::cloud::Converter conv;
    ASSERT_TRUE(conv.Init().ok());
    autoloop::cloud::ConvertOptions copts;
    copts.reference_channel = "/cmd_vel";
    copts.causal_only = true;
    copts.encode_mp4 = true;
    copts.require_privacy_attestation = true;

    const std::string out_dir = (root / "lerobot_out").string();
    // Missing privacy.json -> MUST fail closed.
    EXPECT_FALSE(conv.ConvertEpisode(mcap_file, out_dir, copts).ok());

    // Provide compliant privacy metadata -> MUST succeed and decode all modalities + MP4.
    copts.has_privacy_meta = true;
    copts.privacy_meta.contains_camera_frames = true;
    copts.privacy_meta.desensitized = true;
    copts.privacy_meta.face_blur_applied = true;
    copts.privacy_meta.privacy_policy_version = "gdpr-2026.1";
    ASSERT_TRUE(conv.ConvertEpisode(mcap_file, out_dir, copts).ok());

    std::string ep_jsonl;
    ASSERT_TRUE(autoloop::common::ReadFile(
        out_dir + "/data/chunk-000/episode_000000.jsonl", &ep_jsonl));
    EXPECT_NE(ep_jsonl.find("\"observation.state\":["), std::string::npos);
    EXPECT_NE(ep_jsonl.find("\"action\":["), std::string::npos);
    EXPECT_NE(ep_jsonl.find("\"observation.imu\":["), std::string::npos);
    EXPECT_NE(ep_jsonl.find("\"observation.lidar_summary\":["),
              std::string::npos);

#ifdef AUTOLOOP_WITH_FFMPEG
    const std::string mp4_path =
        out_dir +
        "/videos/chunk-000/observation.images.front/episode_000000.mp4";
    ASSERT_TRUE(std::filesystem::exists(mp4_path));
    std::string mp4_bytes;
    ASSERT_TRUE(autoloop::common::ReadFile(mp4_path, &mp4_bytes));
    EXPECT_NE(mp4_bytes.find("ftyp"), std::string::npos);
#endif

    // 4. DatasetBuilder materializes data/ & videos/ into assembled dataset.
    autoloop::cloud::DatasetBuilder ds_b;
    ASSERT_TRUE(ds_b.Init().ok());
    const std::string assembled = (root / "assembled_ds").string();
    autoloop::cloud::DatasetBuildResult ds_r;
    ASSERT_TRUE(
        ds_b.Build("ds_l2_assembled", assembled,
                   {{validated.episode_id(), validated.robot_id(),
                     validated.content_sha256(), 4, "nav", true, out_dir}},
                   10.0, &ds_r)
            .ok());
    EXPECT_TRUE(std::filesystem::exists(
        assembled + "/data/chunk-000/episode_000000.jsonl"));
#ifdef AUTOLOOP_WITH_FFMPEG
    EXPECT_TRUE(std::filesystem::exists(
        assembled +
        "/videos/chunk-000/observation.images.front/episode_000000.mp4"));
#endif
    std::filesystem::remove_all(root);
}

TEST(ClosedLoopE2E, CloudPipelineServiceAutoIngestsHttpUploadIntoSqliteAndTrace) {
#ifdef AUTOLOOP_WITH_CURL
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_cloud_svc_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    autoloop::common::CloudPipelineOptions popts;
    popts.set_archive_dir((root / "cloud/archive").string());
    popts.set_ingest_dir((root / "cloud/ingest").string());
    popts.set_dedup_index_path((root / "cloud/dedup.jsonl").string());
    popts.set_metadata_db_path((root / "cloud/meta.db").string());
    popts.set_publish_root((root / "cloud/published").string());
    popts.set_http_bind_host("127.0.0.1");
    popts.set_http_port(0);

    autoloop::cloud::CloudPipelineService svc;
    ASSERT_TRUE(svc.Init(popts).ok());
    ASSERT_TRUE(svc.Start().ok());
    ASSERT_GT(svc.bound_port(), 0U);

    // Edge SnapshotWriter + HTTP PUT Uploader -> CloudPipelineService auto-ingests!
    autoloop::robot::SnapshotWriter writer(
        {(root / "edge_rec").string(), "robot_daemon_1"});
    autoloop::robot::TriggerEvent trg;
    trg.kind = autoloop::robot::TriggerKind::kTakeover;
    trg.priority = autoloop::robot::Priority::kP1;
    trg.mono_ns = 200'000'000;
    autoloop::robot::VersionCheck ver;
    ver.admitted = true;
    ver.tuple.set_policy_version("p_svc");
    ver.tuple.set_env_version("env_svc");
    ver.tuple.set_git_sha("1234abcd");
    ver.tuple.set_seed("99");

    std::string ep_dir;
    ASSERT_TRUE(
        writer
            .Write({MakeSample("/odom", "automsgs.msgs.nav_msgs.Odometry",
                               100'000'000, EncodeOdom(0.0, 0.0, 0.0, 0.4, 0.0)),
                    MakeSample("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist",
                               120'000'000, EncodeTwist(0.4, 0.0))},
                   trg, ver, &ep_dir)
            .ok());

    const std::string upload_url = "http://127.0.0.1:" +
                                   std::to_string(svc.bound_port()) +
                                   "/episodes";
    autoloop::robot::Uploader uploader(upload_url);
    uploader.Enqueue({ep_dir, autoloop::robot::Priority::kP1, 0});
    ASSERT_TRUE(uploader.PumpOnce().ok());

    // Wait briefly for scanner thread to ingest uploaded episode.
    for (int i = 0; i < 40 && svc.stats().ingested_ok == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    svc.Stop();

    EXPECT_EQ(svc.stats().ingested_ok, 1U);
    EXPECT_EQ(svc.metadata_store().QueryAdmitted().size(), 1U);
    EXPECT_EQ(svc.trace_index().size(), 1U);

    // Reload persisted TraceIndex from disk to prove restart durability.
    autoloop::cloud::TraceIndex reloaded;
    ASSERT_TRUE(
        reloaded.Init((root / "cloud/trace_index.jsonl").string()).ok());
    EXPECT_EQ(reloaded.size(), 1U);
    std::filesystem::remove_all(root);
#endif
}

TEST(ClosedLoopE2E, CanaryRolloutCohortRoutingMonotonicAndRollback) {
    autoloop::cloud::CanaryRolloutController ctl;
    ASSERT_TRUE(ctl.Start("v3.0", "v2.0").ok());

    // In kShadow: 0% active candidate, 100% shadow candidate.
    for (int i = 0; i < 100; ++i) {
        const auto a = ctl.AssignRobot("robot_" + std::to_string(i));
        EXPECT_EQ(a.active_version, "v2.0");
        EXPECT_EQ(a.shadow_version, "v3.0");
        EXPECT_FALSE(a.in_candidate_cohort);
    }

    auto CollectCohort = [&]() {
        std::vector<int> ids;
        for (int i = 0; i < 200; ++i) {
            if (ctl.AssignRobot("robot_" + std::to_string(i))
                    .in_candidate_cohort) {
                ids.push_back(i);
            }
        }
        return ids;
    };

    ASSERT_EQ(ctl.Evaluate({30, 0.0, 0.0, 0.0, 0.99}).stage,
              autoloop::cloud::RolloutStage::kCanary5);
    const auto c5 = CollectCohort();
    ASSERT_EQ(ctl.Evaluate({30, 0.0, 0.0, 0.0, 0.99}).stage,
              autoloop::cloud::RolloutStage::kStaged25);
    const auto c25 = CollectCohort();
    ASSERT_EQ(ctl.Evaluate({30, 0.0, 0.0, 0.0, 0.99}).stage,
              autoloop::cloud::RolloutStage::kStaged50);
    const auto c50 = CollectCohort();

    // Monotonic superset: every Canary5 robot remains in Staged25 and Staged50.
    EXPECT_GT(c25.size(), c5.size());
    EXPECT_GT(c50.size(), c25.size());
    for (int id : c5) {
        EXPECT_NE(std::find(c25.begin(), c25.end(), id), c25.end());
    }
    for (int id : c25) {
        EXPECT_NE(std::find(c50.begin(), c50.end(), id), c50.end());
    }

    // Circuit breaker rollback immediately returns 100% of fleet to baseline v2.0.
    ASSERT_TRUE(ctl.Evaluate({5, 0.0, 0.2, 0.0, 0.99}).rollback_triggered);
    EXPECT_TRUE(CollectCohort().empty());
    EXPECT_EQ(ctl.AssignRobot("robot_0").active_version, "v2.0");
}

TEST(ClosedLoopE2E, RecorderHttpUploadCampaignPullMetricsTlsAndPostgres) {
#ifdef AUTOLOOP_WITH_CURL
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_prod_net_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    // 1. Start CloudPipelineService with /metrics & /campaigns/latest.
    autoloop::common::CloudPipelineOptions popts;
    popts.set_archive_dir((root / "cloud/archive").string());
    popts.set_ingest_dir((root / "cloud/ingest").string());
    popts.set_dedup_index_path((root / "cloud/dedup.jsonl").string());
    popts.set_metadata_db_path((root / "cloud/meta.db").string());
    popts.set_publish_root((root / "cloud/published").string());
    popts.set_http_bind_host("127.0.0.1");
    popts.set_http_port(0);

    autoloop::cloud::CloudPipelineService svc;
    ASSERT_TRUE(svc.Init(popts).ok());
    ASSERT_TRUE(autoloop::common::EnsureDirectory(
        (root / "cloud/published/campaigns").string()));
    ASSERT_TRUE(autoloop::common::WriteFile(
        (root / "cloud/published/campaigns/latest.json").string(),
        R"({"campaigns":[{"campaign_id":"night_corridor","channel_match":"/scan","priority":"P1","max_captures":5}]})"));
    ASSERT_TRUE(svc.Start().ok());

    // 2. Edge dynamically pulls Trigger Campaign over HTTP.
    autoloop::robot::TriggerCampaignManager cm;
    size_t loaded = 0;
    const std::string base_url =
        "http://127.0.0.1:" + std::to_string(svc.bound_port());
    ASSERT_TRUE(cm.FetchFromUrl(base_url + "/campaigns/latest", &loaded).ok());
    EXPECT_EQ(loaded, 1U);
    const auto matches = cm.Evaluate(
        MakeSample("/scan", "sensor_msgs.LaserScan", 1'000'000'000, "scan"),
        1'000'000'000);
    ASSERT_EQ(matches.size(), 1U);
    EXPECT_EQ(matches[0].campaign_id, "night_corridor");

    // 3. Edge autoloop.recorder writes Zstd MCAP -> UploadEpisodesWithPolicy over HTTP PUT!
    autoloop::robot::recorder::proto::RecorderOptions ropts;
    ropts.set_output_dir((root / "edge_rec").string());
    ropts.set_policy_version("p_http");
    ropts.set_env_version("e_http");
    ropts.set_git_sha("abc999");
    ropts.set_seed("11");
    ropts.set_robot_id("robot_http_1");
    ropts.set_require_version_tuple(true);
    ropts.set_compress_mcap(true);
    autoloop::robot::recorder::Recorder rec;
    ASSERT_TRUE(rec.Configure(ropts));
    auto Push = [&](const std::string& ch, const std::string& tp, int64_t t,
                    const std::string& pl, uint16_t fl) {
        autoloop::robot::recorder::Sample s;
        s.channel = ch;
        s.message_type = tp;
        s.payload = pl;
        s.clock.set_monotonic_ns(t);
        s.clock.set_wall_utc_ns(t);
        s.flags = fl;
        rec.HandleSample(std::move(s));
    };
    Push("/goal_pose", "PoseStamped", 50'000'000, "g",
         autoloop::robot::recorder::kSampleGoal);
    Push("/odom", "Odometry", 100'000'000, EncodeOdom(0.0, 0.0, 0.0, 0.5, 0.0),
         autoloop::robot::recorder::kSampleOdom);
    Push("/cmd_vel", "Twist", 120'000'000, EncodeTwist(0.5, 0.0),
         autoloop::robot::recorder::kSampleCmdVel);
    rec.Shutdown();

    autoloop::robot::recorder::UploadReport urep;
    autoloop::robot::recorder::UploadPolicy upol;
    upol.wifi_connected = true;
    ASSERT_TRUE(autoloop::robot::recorder::UploadEpisodesWithPolicy(
        (root / "edge_rec/episodes").string(), base_url + "/episodes", upol,
        &urep));
    EXPECT_GE(urep.copied, 3);

    for (int i = 0; i < 50 && svc.stats().ingested_ok == 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    EXPECT_EQ(svc.stats().ingested_ok, 1U);

    // 4. Scrape Prometheus /metrics over concurrent HTTP requests.
    auto HttpGet = [](const std::string& url, bool insecure_tls) {
        std::string out;
        CURL* c = curl_easy_init();
        curl_easy_setopt(c, CURLOPT_URL, url.c_str());
        curl_easy_setopt(
            c, CURLOPT_WRITEFUNCTION,
            +[](void* ptr, size_t sz, size_t nm, void* ud) -> size_t {
                static_cast<std::string*>(ud)->append(
                    static_cast<char*>(ptr), sz * nm);
                return sz * nm;
            });
        curl_easy_setopt(c, CURLOPT_WRITEDATA, &out);
        if (insecure_tls) {
            curl_easy_setopt(c, CURLOPT_SSL_VERIFYPEER, 0L);
            curl_easy_setopt(c, CURLOPT_SSL_VERIFYHOST, 0L);
        }
        const CURLcode rc = curl_easy_perform(c);
        curl_easy_cleanup(c);
        return rc == CURLE_OK ? out : std::string{};
    };

    std::vector<std::thread> clients;
    std::atomic<int> ok_scrapes{0};
    for (int i = 0; i < 4; ++i) {
        clients.emplace_back([&]() {
            const std::string m = HttpGet(base_url + "/metrics", false);
            if (m.find("autoloop_cloud_ingested_total 1") != std::string::npos &&
                m.find("autoloop_http_put_episodes_total ") != std::string::npos) {
                ok_scrapes.fetch_add(1);
            }
        });
    }
    for (auto& t : clients) t.join();
    EXPECT_EQ(ok_scrapes.load(), 4);
    svc.Stop();

    // 5. Verify PostgreSQL libpq backend availability & fail-closed connection handling.
#ifdef AUTOLOOP_WITH_LIBPQ
    EXPECT_TRUE(autoloop::cloud::MetadataStore::PostgresAvailable());
    autoloop::cloud::MetadataStore pg_store;
    EXPECT_FALSE(
        pg_store
            .Init("postgresql://127.0.0.1:1/nonexistent?connect_timeout=1")
            .ok());
#endif

    // 6. Verify OpenSSL TLS/HTTPS serving with a fresh ephemeral self-signed certificate.
#ifdef AUTOLOOP_WITH_OPENSSL
    ASSERT_TRUE(autoloop::cloud::HttpModelServer::TlsAvailable());
    const std::string cert = (root / "server.crt").string();
    const std::string key = (root / "server.key").string();
    const std::string gen_cmd =
        "openssl req -x509 -newkey rsa:2048 -nodes -keyout " + key + " -out " +
        cert + " -days 1 -subj /CN=localhost >/dev/null 2>&1";
    if (std::system(gen_cmd.c_str()) == 0) {
        autoloop::cloud::HttpModelServer tls_srv;
        ASSERT_TRUE(
            tls_srv.StartTls((root / "cloud/published").string(), cert, key,
                             "127.0.0.1", 0)
                .ok());
        ASSERT_TRUE(tls_srv.tls_enabled());
        const std::string https_url =
            "https://127.0.0.1:" + std::to_string(tls_srv.bound_port()) +
            "/healthz";
        const std::string body = HttpGet(https_url, true);
        EXPECT_NE(body.find("\"status\":\"ok\""), std::string::npos);
        tls_srv.Stop();
    }
#endif
    std::filesystem::remove_all(root);
#endif
}

TEST(ClosedLoopE2E, MtlsResumableUploadThrottleAndParallelL2Workers) {
#if defined(AUTOLOOP_WITH_CURL) && defined(AUTOLOOP_WITH_OPENSSL)
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_mtls_resumable_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root / "pki");

    const std::string ca_key = (root / "pki/ca.key").string();
    const std::string ca_crt = (root / "pki/ca.crt").string();
    const std::string srv_key = (root / "pki/srv.key").string();
    const std::string srv_csr = (root / "pki/srv.csr").string();
    const std::string srv_crt = (root / "pki/srv.crt").string();
    const std::string srv_ext = (root / "pki/srv.ext").string();
    const std::string cli_key = (root / "pki/cli.key").string();
    const std::string cli_csr = (root / "pki/cli.csr").string();
    const std::string cli_crt = (root / "pki/cli.crt").string();

    ASSERT_TRUE(autoloop::common::WriteFile(
        srv_ext, "subjectAltName=IP:127.0.0.1,DNS:localhost\n"));
    const std::string pki_cmd =
        "openssl req -x509 -newkey rsa:2048 -nodes -keyout " + ca_key +
        " -out " + ca_crt +
        " -days 1 -subj /CN=autoloop-ca >/dev/null 2>&1 && "
        "openssl req -newkey rsa:2048 -nodes -keyout " +
        srv_key + " -out " + srv_csr +
        " -subj /CN=127.0.0.1 >/dev/null 2>&1 && "
        "openssl x509 -req -in " +
        srv_csr + " -CA " + ca_crt + " -CAkey " + ca_key +
        " -CAcreateserial -out " + srv_crt + " -days 1 -extfile " + srv_ext +
        " >/dev/null 2>&1 && "
        "openssl req -newkey rsa:2048 -nodes -keyout " +
        cli_key + " -out " + cli_csr +
        " -subj /CN=robot-fleet-07 >/dev/null 2>&1 && "
        "openssl x509 -req -in " +
        cli_csr + " -CA " + ca_crt + " -CAkey " + ca_key +
        " -CAcreateserial -out " + cli_crt + " -days 1 >/dev/null 2>&1";
    ASSERT_EQ(std::system(pki_cmd.c_str()), 0);

    // Start CloudPipelineService with mTLS + 4 parallel L2 conversion workers.
    autoloop::common::CloudPipelineOptions popts;
    popts.set_archive_dir((root / "cloud/archive").string());
    popts.set_ingest_dir((root / "cloud/ingest").string());
    popts.set_dedup_index_path((root / "cloud/dedup.jsonl").string());
    popts.set_metadata_db_path((root / "cloud/meta.db").string());
    popts.set_publish_root((root / "cloud/published").string());
    popts.set_http_bind_host("127.0.0.1");
    popts.set_http_port(0);

    autoloop::cloud::CloudPipelineService svc;
    svc.SetConversionWorkers(4);
    ASSERT_TRUE(svc.Init(popts).ok());
    ASSERT_TRUE(autoloop::common::EnsureDirectory(
        (root / "cloud/published/campaigns").string()));
    ASSERT_TRUE(autoloop::common::WriteFile(
        (root / "cloud/published/campaigns/latest.json").string(),
        R"({"campaigns":[{"campaign_id":"mtls_camp","channel_match":"/odom","priority":"P1","max_captures":3}]})"));
    ASSERT_TRUE(autoloop::common::EnsureDirectory(
        (root / "cloud/published/v9.0").string()));
    ASSERT_TRUE(autoloop::common::WriteFile(
        (root / "cloud/published/v9.0/model.bin").string(),
        "MTLS_SIGNED_MODEL_PAYLOAD_V9"));

    ASSERT_TRUE(svc.StartTls(srv_crt, srv_key, ca_crt).ok());
    ASSERT_TRUE(svc.tls_enabled());
    ASSERT_TRUE(svc.mtls_enabled());

    const std::string base_url =
        "https://127.0.0.1:" + std::to_string(svc.bound_port());

    // 1. Client WITHOUT client cert MUST fail mTLS handshake.
    autoloop::robot::TriggerCampaignManager cm_fail;
    EXPECT_FALSE(
        cm_fail.FetchFromUrl(base_url + "/campaigns/latest", nullptr, ca_crt)
            .ok());
    EXPECT_FALSE(autoloop::robot::FetchModel(
                     base_url + "/models/v9.0/model.bin",
                     (root / "ota_fail.bin").string(), ca_crt)
                     .ok());

    // 2. Client WITH valid CA + client cert + key succeeds on campaigns & OTA.
    autoloop::robot::TriggerCampaignManager cm_ok;
    size_t loaded = 0;
    ASSERT_TRUE(cm_ok
                    .FetchFromUrl(base_url + "/campaigns/latest", &loaded,
                                  ca_crt, cli_crt, cli_key)
                    .ok());
    EXPECT_EQ(loaded, 1U);
    ASSERT_TRUE(autoloop::robot::FetchModel(base_url + "/models/v9.0/model.bin",
                                            (root / "ota_ok.bin").string(),
                                            ca_crt, cli_crt, cli_key)
                    .ok());
    std::string fetched_model;
    ASSERT_TRUE(autoloop::common::ReadFile((root / "ota_ok.bin").string(),
                                           &fetched_model));
    EXPECT_EQ(fetched_model, "MTLS_SIGNED_MODEL_PAYLOAD_V9");

    // 3. Record 4 distinct Zstd MCAP episodes (>12 KB each) to test resumable PATCH
    //    chunking + interrupt recovery + bandwidth throttle + 4-worker parallel L2!
    for (int ep = 0; ep < 4; ++ep) {
        const std::string rec_dir =
            (root / ("edge_rec_" + std::to_string(ep))).string();
        autoloop::robot::recorder::proto::RecorderOptions ropts;
        ropts.set_output_dir(rec_dir);
        ropts.set_policy_version("p_mtls");
        ropts.set_env_version("e_mtls");
        ropts.set_git_sha("sha_" + std::to_string(ep));
        ropts.set_seed(std::to_string(100 + ep));
        ropts.set_robot_id("robot-fleet-07");
        ropts.set_require_version_tuple(true);
        ropts.set_compress_mcap(true);
        autoloop::robot::recorder::Recorder rec;
        ASSERT_TRUE(rec.Configure(ropts));
        const int64_t wall_base =
            1'700'000'000'000'000'000LL +
            static_cast<int64_t>(ep) * 10'000'000'000LL;
        auto Push = [&](const std::string& ch, const std::string& tp, int64_t t,
                        const std::string& pl, uint16_t fl) {
            autoloop::robot::recorder::Sample s;
            s.channel = ch;
            s.message_type = tp;
            s.payload = pl;
            s.clock.set_monotonic_ns(t);
            s.clock.set_wall_utc_ns(wall_base + t);
            s.flags = fl;
            rec.HandleSample(std::move(s));
        };
        Push("/goal_pose", "PoseStamped", 10'000'000, "g",
             autoloop::robot::recorder::kSampleGoal);
        for (int k = 0; k < 25; ++k) {
            const int64_t t = 50'000'000LL + k * 20'000'000LL;
            Push("/odom", "Odometry", t,
                 EncodeOdom(0.1 * k + ep, 0.0, 0.0, 0.5, 0.0),
                 autoloop::robot::recorder::kSampleOdom);
            Push("/cmd_vel", "Twist", t + 5'000'000LL,
                 EncodeTwist(0.5 + 0.01 * ep, 0.0),
                 autoloop::robot::recorder::kSampleCmdVel);
        }
        rec.Shutdown();

        // Simulate partial upload (.part file on server) for ep == 0 to prove resume!
        if (ep == 0) {
            for (const auto& entry :
                 std::filesystem::directory_iterator(rec_dir + "/episodes")) {
                if (entry.path().extension() == ".mcap") {
                    const std::string stem = entry.path().stem().string();
                    std::string full_bytes;
                    ASSERT_TRUE(autoloop::common::ReadFile(
                        entry.path().string(), &full_bytes));
                    ASSERT_GT(full_bytes.size(), 100U);
                    const size_t half = full_bytes.size() / 2U;
                    const std::string part_dir =
                        (root / "cloud/ingest" / stem).string();
                    ASSERT_TRUE(autoloop::common::EnsureDirectory(part_dir));
                    ASSERT_TRUE(autoloop::common::WriteFile(
                        part_dir + "/" + stem + ".mcap.part",
                        full_bytes.substr(0, half)));
                }
            }
        }

        autoloop::robot::recorder::UploadPolicy upol;
        upol.wifi_connected = true;
        upol.resumable_chunk_bytes = 4096;        // Enable HEAD + PATCH resume.
        upol.max_bytes_per_sec = 4 * 1024 * 1024; // 4 MB/s throttle.
        upol.ca_cert_pem = ca_crt;
        upol.client_cert_pem = cli_crt;
        upol.client_key_pem = cli_key;
        autoloop::robot::recorder::UploadReport rep;
        ASSERT_TRUE(autoloop::robot::recorder::UploadEpisodesWithPolicy(
            rec_dir + "/episodes", base_url + "/episodes", upol, &rep));
        EXPECT_GE(rep.copied, 3);
        EXPECT_GE(rep.resumed, 3);

        // Re-running upload immediately must skip already-completed files (0 bytes resent).
        if (ep == 0) {
            autoloop::robot::recorder::UploadReport rep2;
            ASSERT_TRUE(autoloop::robot::recorder::UploadEpisodesWithPolicy(
                rec_dir + "/episodes", base_url + "/episodes", upol, &rep2));
            EXPECT_EQ(rep2.bytes_copied, 0ULL);
            EXPECT_GE(rep2.resumed, 3);
        }
    }

    // Wait for parallel L2 workers in CloudPipelineService to ingest all 4 episodes.
    for (int i = 0; i < 80 && svc.stats().ingested_ok < 4U; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
    }
    svc.Stop();

    EXPECT_EQ(svc.stats().ingested_ok, 4U);
    EXPECT_EQ(svc.stats().rejected, 0U);
    EXPECT_EQ(svc.metadata_store().QueryAdmitted().size(), 4U);
    EXPECT_EQ(svc.trace_index().size(), 4U);
    std::filesystem::remove_all(root);
#endif
}

TEST(ClosedLoopE2E, S3CompatibleObjectStoreSigV4AndLiveCrud) {
    // 1. Deterministic AWS SigV4 signature verification (official AWS test vector).
    const auto hdrs = autoloop::cloud::S3CompatibleObjectStore::BuildSigV4Headers(
        "GET", "examplebucket.s3.amazonaws.com", "/test.txt", "",
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855",
        "us-east-1", "AKIAIOSFODNN7EXAMPLE",
        "wJalrXUtnFEMI/K7MDENG/bPxRfiCYEXAMPLEKEY", "20130524T000000Z");
    EXPECT_NE(hdrs.authorization.find("AWS4-HMAC-SHA256 Credential="
                                      "AKIAIOSFODNN7EXAMPLE/20130524/us-east-1/"
                                      "s3/aws4_request"),
              std::string::npos);
    EXPECT_NE(
        hdrs.authorization.find("SignedHeaders=host;x-amz-content-sha256;x-amz-date"),
        std::string::npos);
    EXPECT_NE(hdrs.authorization.find("Signature="), std::string::npos);
    EXPECT_EQ(hdrs.authorization.size(),
              hdrs.authorization.find("Signature=") + 10U + 64U);

#ifdef AUTOLOOP_WITH_CURL
    // 2. Live HTTP PUT / HEAD / GET / LIST / DELETE against in-process S3 mock server.
    int lfd = ::socket(AF_INET, SOCK_STREAM, 0);
    ASSERT_GE(lfd, 0);
    int opt = 1;
    ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = 0;
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    ASSERT_EQ(::bind(lfd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)), 0);
    ASSERT_EQ(::listen(lfd, 16), 0);
    sockaddr_in bound{};
    socklen_t blen = sizeof(bound);
    ASSERT_EQ(::getsockname(lfd, reinterpret_cast<sockaddr*>(&bound), &blen), 0);
    const uint16_t port = ntohs(bound.sin_port);

    std::atomic<bool> stop{false};
    std::atomic<int> sigv4_seen{0};
    std::map<std::string, std::string> bucket_objects;
    std::thread mock_s3([&]() {
        timeval tv{0, 100000};
        ::setsockopt(lfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        while (!stop.load()) {
            int cfd = ::accept(lfd, nullptr, nullptr);
            if (cfd < 0) continue;
            std::string req;
            char buf[4096];
            size_t hdr_end = std::string::npos;
            while (hdr_end == std::string::npos) {
                ssize_t n = ::recv(cfd, buf, sizeof(buf), 0);
                if (n <= 0) break;
                req.append(buf, static_cast<size_t>(n));
                hdr_end = req.find("\r\n\r\n");
            }
            if (hdr_end == std::string::npos) {
                ::close(cfd);
                continue;
            }
            const std::string hblk = req.substr(0, hdr_end);
            if (hblk.find("AWS4-HMAC-SHA256") != std::string::npos) {
                sigv4_seen.fetch_add(1);
            }
            std::istringstream iss(hblk.substr(0, hblk.find("\r\n")));
            std::string method, target;
            iss >> method >> target;
            size_t cl = 0;
            const auto cl_pos = hblk.find("Content-Length:");
            if (cl_pos != std::string::npos) {
                const auto nl = hblk.find("\r\n", cl_pos);
                cl = std::stoull(hblk.substr(cl_pos + 15, nl - (cl_pos + 15)));
            }
            std::string body = req.substr(hdr_end + 4);
            while (body.size() < cl) {
                ssize_t n = ::recv(cfd, buf, sizeof(buf), 0);
                if (n <= 0) break;
                body.append(buf, static_cast<size_t>(n));
            }
            body.resize(std::min(body.size(), cl));

            std::string resp;
            if (method == "PUT") {
                const std::string key = target.substr(strlen("/autoloop/"));
                bucket_objects[key] = body;
                resp = "HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
            } else if (method == "HEAD") {
                const std::string key = target.substr(strlen("/autoloop/"));
                auto it = bucket_objects.find(key);
                if (it != bucket_objects.end()) {
                    resp = "HTTP/1.1 200 OK\r\nContent-Length: " +
                           std::to_string(it->second.size()) +
                           "\r\nConnection: close\r\n\r\n";
                } else {
                    resp = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                }
            } else if (method == "GET" && target.find("list-type=2") != std::string::npos) {
                std::ostringstream xml;
                xml << "<ListBucketResult>";
                for (const auto& [k, _] : bucket_objects) {
                    xml << "<Contents><Key>" << k << "</Key></Contents>";
                }
                xml << "</ListBucketResult>";
                const std::string x = xml.str();
                resp = "HTTP/1.1 200 OK\r\nContent-Length: " +
                       std::to_string(x.size()) +
                       "\r\nConnection: close\r\n\r\n" + x;
            } else if (method == "GET") {
                const std::string key = target.substr(strlen("/autoloop/"));
                auto it = bucket_objects.find(key);
                if (it != bucket_objects.end()) {
                    resp = "HTTP/1.1 200 OK\r\nContent-Length: " +
                           std::to_string(it->second.size()) +
                           "\r\nConnection: close\r\n\r\n" + it->second;
                } else {
                    resp = "HTTP/1.1 404 Not Found\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                }
            } else if (method == "DELETE") {
                const std::string key = target.substr(strlen("/autoloop/"));
                bucket_objects.erase(key);
                resp = "HTTP/1.1 204 No Content\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
            }
            (void)::send(cfd, resp.data(), resp.size(), 0);
            ::close(cfd);
        }
    });

    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_s3_store_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);
    const std::string src = (root / "ep.mcap").string();
    const std::string dst = (root / "ep_dl.mcap").string();
    ASSERT_TRUE(autoloop::common::WriteFile(src, "S3_MCAP_PAYLOAD_BYTES_12345"));
    std::string sha;
    ASSERT_TRUE(autoloop::common::Sha256File(src, &sha));

    autoloop::cloud::S3Config s3cfg;
    s3cfg.endpoint_url = "http://127.0.0.1:" + std::to_string(port);
    s3cfg.bucket = "autoloop";
    s3cfg.region = "us-east-1";
    s3cfg.access_key = "AKIA_TEST";
    s3cfg.secret_key = "SECRET_TEST";
    autoloop::cloud::S3CompatibleObjectStore store(s3cfg);

    ASSERT_TRUE(store.PutFile("episodes/ep_1/ep_1.mcap", src, sha).ok());
    EXPECT_TRUE(store.Exists("episodes/ep_1/ep_1.mcap"));
    const auto listed = store.List("episodes/");
    ASSERT_EQ(listed.size(), 1U);
    EXPECT_EQ(listed[0], "episodes/ep_1/ep_1.mcap");
    ASSERT_TRUE(store.GetFile("episodes/ep_1/ep_1.mcap", dst).ok());
    std::string dl;
    ASSERT_TRUE(autoloop::common::ReadFile(dst, &dl));
    EXPECT_EQ(dl, "S3_MCAP_PAYLOAD_BYTES_12345");
    ASSERT_TRUE(store.Delete("episodes/ep_1/ep_1.mcap").ok());
    EXPECT_FALSE(store.Exists("episodes/ep_1/ep_1.mcap"));
    EXPECT_GE(sigv4_seen.load(), 5);

    stop.store(true);
    mock_s3.join();
    ::close(lfd);
    std::filesystem::remove_all(root);
#endif
}

TEST(ClosedLoopE2E, L0AutoPrivacyDetectorAndL3WebReviewWorkbench) {
    // 1. L0 Automatic privacy detection (skin-tone face + high-contrast plate) + blur + PrivacyGate.
    autoloop::robot::CameraDriver cam;
    ASSERT_TRUE(cam.Init(64, 48, 3).ok());
    automsgs::msgs::sensor_msgs::Image frame;
    autoloop::common::SetHeaderStampNs(frame.mutable_header(), 100'000'000,
                                       "camera");
    frame.set_width(64);
    frame.set_height(48);
    frame.set_encoding("rgb8");
    frame.set_step(64 * 3);
    std::string px(64U * 48U * 3U, static_cast<char>(40));
    // Paint skin-tone face patch (top-left, varied pattern so blur alters hash).
    for (uint32_t y = 4; y < 18; ++y) {
        for (uint32_t x = 6; x < 18; ++x) {
            const size_t idx = (y * 64U + x) * 3U;
            px[idx] = static_cast<char>(200 + ((x + y) % 20));
            px[idx + 1] = static_cast<char>(152);
            px[idx + 2] = static_cast<char>(122);
        }
    }
    // Paint high-contrast license plate strip (bottom, 24x6 => aspect 4.0).
    for (uint32_t y = 32; y < 38; ++y) {
        for (uint32_t x = 28; x < 52; ++x) {
            const size_t idx = (y * 64U + x) * 3U;
            const char v = static_cast<char>(((x % 2) == 0) ? 245 : 15);
            px[idx] = v;
            px[idx + 1] = v;
            px[idx + 2] = v;
        }
    }
    frame.set_data(px);
    autoloop::robot::DesensitizedFrameAttestation att;
    ASSERT_TRUE(cam.AutoDesensitize(&frame, 4, &att).ok());
    EXPECT_TRUE(att.applied);
    EXPECT_GE(att.faces_blurred, 1U);
    EXPECT_GE(att.plates_blurred, 1U);
    EXPECT_EQ(att.detector_version, "heuristic-ycbcr-plate-v1");
    EXPECT_NE(att.raw_sha256, att.blurred_sha256);

    // Feed L0 attestation directly into L2 PrivacyGate (with cryptographic digest binding).
    autoloop::cloud::PrivacyMetadata pmeta;
    pmeta.contains_camera_frames = true;
    pmeta.desensitized = att.applied;
    pmeta.face_blur_applied = (att.faces_blurred > 0);
    pmeta.plate_blur_applied = (att.plates_blurred > 0);
    pmeta.privacy_policy_version = att.detector_version;
    pmeta.expected_frame_sha256 = att.blurred_sha256;
    pmeta.attestation_sha256 = att.blurred_sha256;
    autoloop::cloud::PrivacyGate pgate;
    EXPECT_TRUE(pgate.Evaluate(pmeta, true).compliant);

    // Verify pluggable CallbackPrivacyDetector (e.g., ONNX/TensorRT adapter).
    cam.SetPrivacyDetector(
        std::make_shared<autoloop::robot::CallbackPrivacyDetector>(
            "onnx-scrfd-v2", [](const automsgs::msgs::sensor_msgs::Image&) {
                automsgs::msgs::sensor_msgs::RegionOfInterest r;
                r.set_x_offset(0);
                r.set_y_offset(0);
                r.set_width(8);
                r.set_height(8);
                return std::vector<autoloop::robot::DetectedSensitiveRoi>{
                    {r, autoloop::robot::SensitiveKind::kFace, 0.99}};
            }));
    autoloop::robot::DesensitizedFrameAttestation att2;
    ASSERT_TRUE(cam.AutoDesensitize(&frame, 4, &att2).ok());
    EXPECT_EQ(att2.detector_version, "onnx-scrfd-v2");
    EXPECT_EQ(att2.faces_blurred, 1U);

#ifdef AUTOLOOP_WITH_CURL
    // 2. L3 Embedded Human Review Web UI (/review) & REST API (/api/review/*).
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_l3_review_ui_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    autoloop::common::CloudPipelineOptions popts;
    popts.set_archive_dir((root / "cloud/archive").string());
    popts.set_ingest_dir((root / "cloud/ingest").string());
    popts.set_dedup_index_path((root / "cloud/dedup.jsonl").string());
    popts.set_metadata_db_path((root / "cloud/meta.db").string());
    popts.set_publish_root((root / "cloud/published").string());
    popts.set_review_queue_path((root / "cloud/review_queue.jsonl").string());
    popts.set_regression_set_path((root / "cloud/regression_set.jsonl").string());
    popts.set_http_bind_host("127.0.0.1");
    popts.set_http_port(0);
    popts.set_conversion_workers(2);

    autoloop::cloud::CloudPipelineService svc;
    ASSERT_TRUE(svc.Init(popts).ok());
    ASSERT_TRUE(svc.Start().ok());

    // Ingest one P0 episode via SnapshotWriter -> ProcessEpisode.
    autoloop::robot::SnapshotWriter sw({(root / "snap").string(), "robot_rev_1"});
    autoloop::robot::VersionCheck ver;
    ver.admitted = true;
    ver.tuple.set_policy_version("pol_rev");
    ver.tuple.set_env_version("env_rev");
    ver.tuple.set_git_sha("feedface");
    ver.tuple.set_seed("777");
    autoloop::robot::TriggerEvent trg;
    trg.kind = autoloop::robot::TriggerKind::kTakeover;
    trg.priority = autoloop::robot::Priority::kP0;
    trg.mono_ns = 120'000'000;
    std::string ep_dir;
    ASSERT_TRUE(
        sw.Write({MakeSample("/odom", "automsgs.msgs.nav_msgs.Odometry",
                             100'000'000, EncodeOdom(0, 0, 0, 0.3, 0)),
                  MakeSample("/cmd_vel", "automsgs.msgs.geometry_msgs.Twist",
                             120'000'000, EncodeTwist(0.3, 0))},
                 trg, ver, &ep_dir)
            .ok());
    const std::string ep_id =
        std::filesystem::path(ep_dir).filename().string();
    ASSERT_TRUE(svc.ProcessEpisode(ep_dir).ok());
    EXPECT_EQ(svc.review_queue().PendingCount(), 1U);

    auto CurlReq = [](const std::string& url, const std::string& post_json,
                      long* http_code) {
        std::string resp;
        CURL* c = curl_easy_init();
        curl_easy_setopt(c, CURLOPT_URL, url.c_str());
        curl_easy_setopt(
            c, CURLOPT_WRITEFUNCTION,
            +[](void* ptr, size_t sz, size_t nm, void* ud) -> size_t {
                static_cast<std::string*>(ud)->append(
                    static_cast<char*>(ptr), sz * nm);
                return sz * nm;
            });
        curl_easy_setopt(c, CURLOPT_WRITEDATA, &resp);
        struct curl_slist* hdrs = nullptr;
        if (!post_json.empty()) {
            hdrs = curl_slist_append(hdrs, "Content-Type: application/json");
            curl_easy_setopt(c, CURLOPT_HTTPHEADER, hdrs);
            curl_easy_setopt(c, CURLOPT_POSTFIELDS, post_json.c_str());
        }
        const CURLcode rc = curl_easy_perform(c);
        curl_easy_getinfo(c, CURLINFO_RESPONSE_CODE, http_code);
        if (hdrs != nullptr) curl_slist_free_all(hdrs);
        curl_easy_cleanup(c);
        return rc == CURLE_OK ? resp : std::string{};
    };

    const std::string base =
        "http://127.0.0.1:" + std::to_string(svc.bound_port());
    long code = 0;
    const std::string html = CurlReq(base + "/review", "", &code);
    EXPECT_EQ(code, 200);
    EXPECT_NE(html.find("Autoloop L3 Human Review Workbench"), std::string::npos);

    const std::string items_json =
        CurlReq(base + "/api/review/items", "", &code);
    EXPECT_EQ(code, 200);
    EXPECT_NE(items_json.find(ep_id), std::string::npos);
    EXPECT_NE(items_json.find("\"pending_count\":1"), std::string::npos);

    const std::string dec_resp = CurlReq(
        base + "/api/review/decide",
        "{\"episode_id\":\"" + ep_id +
            "\",\"action\":\"promote_regression\",\"reviewer\":\"lead_qa\","
            "\"note\":\"confirmed P0\"}",
        &code);
    EXPECT_EQ(code, 200);
    EXPECT_NE(dec_resp.find("\"promoted\":true"), std::string::npos);
    EXPECT_EQ(svc.review_queue().PendingCount(), 0U);
    EXPECT_EQ(svc.regression_set().size(), 1U);
    svc.Stop();

    // Restart CloudPipelineService and verify persisted ReviewQueue & RegressionSet reload.
    autoloop::cloud::CloudPipelineService reloaded;
    ASSERT_TRUE(reloaded.Init(popts).ok());
    EXPECT_EQ(reloaded.review_queue().ApprovedIds().size(), 1U);
    EXPECT_EQ(reloaded.regression_set().size(), 1U);
    std::filesystem::remove_all(root);
#endif
}

TEST(ClosedLoopE2E, ParquetBinaryCrossLangTrainingAndKmsKeyRingRotation) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_parquet_kms_e2e";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    // 1. Write multi-modal MCAP -> Convert -> Native binary Apache Parquet v1!
    autoloop::robot::SnapshotWriter sw({(root / "snap").string(), "robot_pq_1"});
    autoloop::robot::VersionCheck ver;
    ver.admitted = true;
    ver.tuple.set_policy_version("pol_pq");
    ver.tuple.set_env_version("env_pq");
    ver.tuple.set_git_sha("abcdef01");
    ver.tuple.set_seed("42");
    autoloop::robot::TriggerEvent trg;
    trg.kind = autoloop::robot::TriggerKind::kTakeover;
    trg.priority = autoloop::robot::Priority::kP1;
    trg.mono_ns = 1'000'000'000;

    std::vector<autoloop::robot::Sample> samples;
    for (int k = 0; k < 20; ++k) {
        const int64_t t = 100'000'000LL + k * 50'000'000LL;
        samples.push_back(MakeSample("/odom", "automsgs.msgs.nav_msgs.Odometry",
                                     t, EncodeOdom(0.1 * k, 0.0, 0.0, 0.5, 0.0)));
        samples.push_back(MakeSample("/cmd_vel",
                                     "automsgs.msgs.geometry_msgs.Twist",
                                     t + 10'000'000LL, EncodeTwist(0.5, 0.0)));
    }
    std::string ep_dir;
    ASSERT_TRUE(sw.Write(samples, trg, ver, &ep_dir).ok());

    const std::string ep_out = (root / "lerobot_ep").string();
    autoloop::cloud::Converter conv;
    ASSERT_TRUE(conv.Init().ok());
    ASSERT_TRUE(conv.ConvertEpisode(ep_dir, ep_out).ok());

    const std::string pq_path =
        ep_out + "/data/chunk-000/episode_000000.parquet";
    ASSERT_TRUE(autoloop::common::PathExists(pq_path));

    autoloop::cloud::ParquetFileSummary pq_sum;
    ASSERT_TRUE(
        autoloop::cloud::ParquetWriter::InspectParquetFile(pq_path, &pq_sum)
            .ok());
    EXPECT_EQ(pq_sum.version, 1);
    EXPECT_EQ(pq_sum.num_rows, 20);
    EXPECT_EQ(pq_sum.created_by, "autoloop-parquet-cpp20");
    EXPECT_NE(std::find(pq_sum.column_names.begin(), pq_sum.column_names.end(),
                        "observation.state.0"),
              pq_sum.column_names.end());
    EXPECT_NE(std::find(pq_sum.column_names.begin(), pq_sum.column_names.end(),
                        "action.0"),
              pq_sum.column_names.end());

    // 2. Assemble LeRobot dataset via DatasetBuilder (propagates .parquet), remove .jsonl
    //    so Python train_lerobot.py MUST decode our C++20 binary .parquet natively!
    autoloop::cloud::DatasetBuilder builder;
    ASSERT_TRUE(builder.Init().ok());
    autoloop::cloud::DatasetBuildResult ds_res;
    autoloop::common::EpisodeSidecar sc;
    ASSERT_TRUE(autoloop::cloud::RecordReceiver::Validate(ep_dir, &sc).ok());
    const std::string ds_dir = (root / "dataset").string();
    ASSERT_TRUE(
        builder
            .Build("ds_parquet_v1", ds_dir,
                   {{sc.episode_id(), sc.robot_id(), sc.content_sha256(), 20U,
                     "navigate", true, ep_out}},
                   10.0, &ds_res)
            .ok());
    const std::string ds_pq =
        ds_dir + "/data/chunk-000/episode_000000.parquet";
    const std::string ds_jsonl =
        ds_dir + "/data/chunk-000/episode_000000.jsonl";
    ASSERT_TRUE(autoloop::common::PathExists(ds_pq));
    std::filesystem::remove(ds_jsonl);  // Force binary Parquet-only training!

    const std::string train_script =
        "/workspace/autonomy/autoloop/autoloop/cloud/training/policies/train_lerobot.py";
    const std::string eval_script =
        "/workspace/autonomy/autoloop/autoloop/cloud/training/eval/eval_policy.py";
    if (autoloop::common::PathExists(train_script)) {
        const std::string ckpt_dir = (root / "ckpt").string();
        const std::string train_cmd =
            "python3 " + train_script + " --dataset " + ds_dir + " --out " +
            ckpt_dir + " --epochs 30 --seed 7 >/dev/null 2>&1";
        ASSERT_EQ(std::system(train_cmd.c_str()), 0);
        std::string metrics_str;
        ASSERT_TRUE(
            autoloop::common::ReadFile(ckpt_dir + "/metrics.json", &metrics_str));
        EXPECT_NE(metrics_str.find("\"data_format\": \"parquet\""),
                  std::string::npos);
        EXPECT_NE(metrics_str.find("\"training_samples\": 20"),
                  std::string::npos);
        EXPECT_TRUE(
            autoloop::common::PathExists(ckpt_dir + "/experiment_log.jsonl"));

        // Run closed-loop 2D rollout evaluation on the trained checkpoint.
        const std::string scenes_path = (root / "scenes.jsonl").string();
        ASSERT_TRUE(autoloop::common::WriteFile(
            scenes_path,
            R"({"scene_id":"straight_1m","start":[0.0,0.0,0.0],"goal":[1.0,0.0],"goal_tolerance_m":0.35,"max_steps":60,"baseline_success":true})"
            "\n"));
        const std::string eval_out = (root / "eval_report.json").string();
        const std::string eval_cmd =
            "python3 " + eval_script + " --checkpoint " + ckpt_dir +
            "/model.bin --scenes " + scenes_path + " --out " + eval_out +
            " >/dev/null 2>&1";
        ASSERT_EQ(std::system(eval_cmd.c_str()), 0);
        std::string eval_str;
        ASSERT_TRUE(autoloop::common::ReadFile(eval_out, &eval_str));
        EXPECT_NE(eval_str.find("\"gate_passed\": true"), std::string::npos);
        EXPECT_NE(eval_str.find("\"rollout_evaluated\": 1"), std::string::npos);
    }

    // 3. KMS/HSM IArtifactSigner + Ed25519KeyRing zero-downtime key rotation & revocation.
#ifdef AUTOLOOP_WITH_OPENSSL
    autoloop::common::Ed25519KeyPair kp1, kp2;
    ASSERT_TRUE(autoloop::common::GenerateEd25519KeyPair(&kp1));
    ASSERT_TRUE(autoloop::common::GenerateEd25519KeyPair(&kp2));

    autoloop::robot::Ed25519KeyRing ring;
    ASSERT_TRUE(ring.AddTrustedKey("kms-key-2026-q1", kp1.public_key_hex).ok());
    ASSERT_TRUE(ring.AddTrustedKey("kms-key-2026-q2", kp2.public_key_hex).ok());
    EXPECT_EQ(ring.ActiveKeyCount(), 2U);

    const std::string src_model = (root / "candidate_model.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(src_model, "KMS_SIGNED_WEIGHTS_V10"));
    std::string model_sha;
    ASSERT_TRUE(autoloop::common::Sha256File(src_model, &model_sha));

    autoloop::cloud::ModelPublisher pub;
    ASSERT_TRUE(pub.Init().ok());
    const std::string pub_root = (root / "published").string();

    // Publish v10.0 signed by key k1 via LocalEd25519Signer.
    autoloop::cloud::PublishRequest req1;
    req1.version = "v10.0";
    req1.src_artifact = src_model;
    req1.expected_sha256 = model_sha;
    req1.dataset_id = "ds_parquet_v1";
    req1.publish_root = pub_root;
    req1.signer = std::make_shared<autoloop::cloud::LocalEd25519Signer>(
        "kms-key-2026-q1", kp1.private_key_hex);
    req1.safety_ok = true;
    req1.regression_ok = true;
    req1.replay_ok = true;
    std::string art1, sig1;
    ASSERT_TRUE(pub.Publish(req1, &art1, &sig1).ok());

    // Publish v11.0 signed by key k2 via CallbackKmsSigner (KMS/HSM adapter).
    autoloop::cloud::PublishRequest req2 = req1;
    req2.version = "v11.0";
    req2.signer = std::make_shared<autoloop::cloud::CallbackKmsSigner>(
        "kms-key-2026-q2", "ed25519",
        [&](const std::string& payload, std::string* sig_out) {
            return autoloop::common::Ed25519SignHex(kp2.private_key_hex,
                                                    payload, sig_out)
                       ? autoloop::common::Status::OK()
                       : autoloop::common::Status::Error("kms sign failed");
        });
    std::string art2, sig2;
    ASSERT_TRUE(pub.Publish(req2, &art2, &sig2).ok());

    std::string man2;
    ASSERT_TRUE(
        autoloop::common::ReadFile(pub_root + "/v11.0/manifest.json", &man2));
    EXPECT_NE(man2.find("kms-key-2026-q2"), std::string::npos);

    autoloop::robot::ModelSync sync((root / "reg").string(),
                                    (root / "cache").string());
    // Both k1 and k2 accepted during rotation overlap window.
    ASSERT_TRUE(sync.SyncWithKeyRing(art1, "v10.0", model_sha, "ds_parquet_v1",
                                     "kms-key-2026-q1", sig1, ring)
                    .ok());
    EXPECT_EQ(sync.Current(), "v10.0");
    ASSERT_TRUE(sync.SyncWithKeyRing(art2, "v11.0", model_sha, "ds_parquet_v1",
                                     "kms-key-2026-q2", sig2, ring)
                    .ok());
    EXPECT_EQ(sync.Current(), "v11.0");

    // Revoke k1 -> any artifact signed by k1 is immediately rejected fail-closed!
    ring.RevokeKey("kms-key-2026-q1");
    EXPECT_TRUE(ring.IsRevoked("kms-key-2026-q1"));
    EXPECT_FALSE(sync.SyncWithKeyRing(art1, "v10.1", model_sha, "ds_parquet_v1",
                                      "kms-key-2026-q1", sig1, ring)
                     .ok());
    EXPECT_EQ(sync.Current(), "v11.0");
#endif
    std::filesystem::remove_all(root);
}
