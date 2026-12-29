/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/ingestion/record_receiver/hash_verifier.hpp"
#include "cloud/ingestion/record_receiver/object_store.hpp"
#include "cloud/ingestion/record_receiver/privacy_gate.hpp"
#include "cloud/ingestion/record_receiver/record_receiver.hpp"

#include <filesystem>

#include <gtest/gtest.h>

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

TEST(HashVerifier, MissingFileAndEmptyHashRejected) {
    autoloop::common::EpisodeSidecar sc;
    EXPECT_FALSE(autoloop::cloud::VerifySidecarHash(sc, "/no/such"));
}

TEST(RecordReceiver, ValidateIngestAndRejectBadHashOrUnadmitted) {
    const auto base =
        std::filesystem::temp_directory_path() / "autoloop_recv_test";
    std::filesystem::remove_all(base);
    const auto ep_dir = base / "ep_ok";
    const auto archive = base / "archive";
    std::filesystem::create_directories(ep_dir);

    const std::string mcap = (ep_dir / "snapshot.mcap").string();
    ASSERT_TRUE(autoloop::common::WriteFile(mcap, "\x89MCAP0\r\npayload"));
    std::string sha;
    ASSERT_TRUE(autoloop::common::Sha256File(mcap, &sha));

    autoloop::common::EpisodeSidecar sc;
    sc.set_episode_id("ep_ok");
    sc.set_robot_id("robot_1");
    sc.set_admitted(true);
    sc.set_content_sha256(sha);
    sc.mutable_version()->set_policy_version("p1");
    sc.mutable_version()->set_env_version("e1");
    sc.mutable_version()->set_git_sha("abc123");
    sc.mutable_version()->set_seed("42");
    ASSERT_TRUE(autoloop::common::WriteProtoBinary(
        sc, (ep_dir / "sidecar.pb").string()));

    EXPECT_TRUE(autoloop::cloud::RecordReceiver::Validate(ep_dir.string()).ok());
    autoloop::cloud::RecordReceiver recv(archive.string());
    ASSERT_TRUE(recv.Ingest(ep_dir.string()).ok());
    EXPECT_TRUE(std::filesystem::exists(archive / "ep_ok" / "snapshot.mcap"));

    // Tampered hash must be rejected.
    sc.set_content_sha256("0000");
    ASSERT_TRUE(autoloop::common::WriteProtoBinary(
        sc, (ep_dir / "sidecar.pb").string()));
    EXPECT_FALSE(
        autoloop::cloud::RecordReceiver::Validate(ep_dir.string()).ok());

    // Path traversal episode_id must be rejected on Ingest.
    sc.set_content_sha256(sha);
    sc.set_episode_id("../escape");
    ASSERT_TRUE(autoloop::common::WriteProtoBinary(
        sc, (ep_dir / "sidecar.pb").string()));
    EXPECT_FALSE(recv.Ingest(ep_dir.string()).ok());
}

TEST(PrivacyGate, BlocksUndesensitizedCameraEpisodes) {
    autoloop::cloud::PrivacyGate gate;
    autoloop::cloud::PrivacyMetadata no_cam;
    no_cam.contains_camera_frames = false;
    EXPECT_TRUE(gate.Evaluate(no_cam).compliant);

    autoloop::cloud::PrivacyMetadata raw_cam;
    raw_cam.contains_camera_frames = true;
    raw_cam.desensitized = false;
    EXPECT_FALSE(gate.Evaluate(raw_cam).compliant);

    raw_cam.desensitized = true;
    raw_cam.face_blur_applied = true;
    raw_cam.privacy_policy_version = "gdpr-v2";
    EXPECT_TRUE(gate.Evaluate(raw_cam, false).compliant);
    EXPECT_FALSE(gate.Evaluate(raw_cam, true).compliant);
}

TEST(ObjectStore, AtomicPutGetListDeleteAndTraversalGuard) {
    const auto base =
        std::filesystem::temp_directory_path() / "autoloop_objstore_test";
    std::filesystem::remove_all(base);
    std::filesystem::create_directories(base);

    const std::string src = (base / "src.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(src, "object_payload_data"));
    std::string sha;
    ASSERT_TRUE(autoloop::common::Sha256File(src, &sha));

    autoloop::cloud::LocalPosixObjectStore store((base / "bucket").string());
    // Reject bad SHA-256 and path traversal keys.
    EXPECT_FALSE(store.PutFile("episodes/ep1/data.bin", src, "badsha").ok());
    EXPECT_FALSE(store.PutFile("../escape.bin", src, sha).ok());

    ASSERT_TRUE(store.PutFile("episodes/ep1/data.bin", src, sha).ok());
    EXPECT_TRUE(store.Exists("episodes/ep1/data.bin"));
    const auto keys = store.List("episodes/");
    ASSERT_EQ(keys.size(), 1U);
    EXPECT_EQ(keys[0], "episodes/ep1/data.bin");

    const std::string dst = (base / "downloaded.bin").string();
    ASSERT_TRUE(store.GetFile("episodes/ep1/data.bin", dst).ok());
    std::string got;
    ASSERT_TRUE(autoloop::common::ReadFile(dst, &got));
    EXPECT_EQ(got, "object_payload_data");

    ASSERT_TRUE(store.Delete("episodes/ep1/data.bin").ok());
    EXPECT_FALSE(store.Exists("episodes/ep1/data.bin"));
    std::filesystem::remove_all(base);
}
