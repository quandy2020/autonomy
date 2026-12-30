/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file record_receiver.cpp
 * @brief Dual-layout episode validator, PrivacyGate enforcer, and atomic archiver.
 */

#include "cloud/ingestion/record_receiver/record_receiver.hpp"

#include <filesystem>
#include <vector>

#include "nlohmann/json.hpp"

#include "cloud/ingestion/record_receiver/hash_verifier.hpp"
#include "common/base/path_util.hpp"
#include "robot/data_agent/version_stamp/version_tuple.hpp"
#include "robot/recorder/proto/evidence.pb.h"

namespace autoloop {
namespace cloud {
namespace {

namespace fs = std::filesystem;

bool FindRecorderMcap(const std::string& episode_path, std::string* mcap_out) {
    std::error_code ec;
    if (fs::is_regular_file(episode_path, ec) &&
        fs::path(episode_path).extension() == ".mcap") {
        *mcap_out = episode_path;
        return true;
    }
    if (!fs::is_directory(episode_path, ec)) {
        return false;
    }
    std::vector<std::string> mcaps;
    for (const auto& entry : fs::directory_iterator(episode_path, ec)) {
        if (entry.is_regular_file() && entry.path().extension() == ".mcap") {
            mcaps.push_back(entry.path().string());
        }
    }
    if (mcaps.size() == 1U) {
        *mcap_out = mcaps.front();
        return true;
    }
    return false;
}

int32_t ConvertPriority(robot::recorder::proto::Priority p) {
    switch (p) {
        case robot::recorder::proto::PRIORITY_P0:
            return 0;
        case robot::recorder::proto::PRIORITY_P1:
            return 1;
        case robot::recorder::proto::PRIORITY_P2:
            return 2;
        case robot::recorder::proto::PRIORITY_P3:
            return 3;
        default:
            return 3;
    }
}

common::Status LoadRecorderSidecar(const std::string& mcap_path,
                                   common::EpisodeSidecar* out) {
    const fs::path mp(mcap_path);
    const std::string base = (mp.parent_path() / mp.stem()).string();
    const std::string sc_pb = base + ".sidecar.pb";
    const std::string manifest_path = base + ".manifest.json";

    robot::recorder::proto::EpisodeSidecar rsc;
    const bool has_rsc =
        common::PathExists(sc_pb) && common::ReadProtoBinary(sc_pb, &rsc);

    nlohmann::json mj;
    bool has_manifest = false;
    std::string m_content;
    if (common::PathExists(manifest_path) &&
        common::ReadFile(manifest_path, &m_content)) {
        mj = nlohmann::json::parse(m_content, nullptr, false);
        has_manifest = !mj.is_discarded() && mj.is_object();
    }
    if (!has_rsc && !has_manifest) {
        return common::Status::Error("missing recorder sidecar or manifest");
    }

    common::EpisodeSidecar sc;
    if (has_rsc) {
        const auto& h = rsc.header();
        sc.set_episode_id(h.episode_id());
        sc.set_robot_id(h.robot_id());
        sc.set_admitted(h.admitted());
        sc.set_priority(ConvertPriority(h.priority()));
        sc.mutable_start()->set_mono_ns(h.start().monotonic_ns());
        sc.mutable_start()->set_utc_ns(h.start().wall_utc_ns());
        sc.mutable_end()->set_mono_ns(h.end().monotonic_ns());
        sc.mutable_end()->set_utc_ns(h.end().wall_utc_ns());
        sc.mutable_version()->set_policy_version(h.version().policy_version());
        sc.mutable_version()->set_env_version(h.version().env_version());
        sc.mutable_version()->set_git_sha(h.version().git_sha());
        sc.mutable_version()->set_seed(h.version().seed());
    }
    if (has_manifest) {
        if (sc.episode_id().empty()) {
            sc.set_episode_id(mj.value("episode_id", ""));
        }
        if (sc.robot_id().empty()) {
            sc.set_robot_id(mj.value("robot_id", ""));
        }
        if (!has_rsc) {
            sc.set_admitted(mj.value("admitted", false));
        }
        const std::string sha = mj.value("content_sha256", "");
        if (!sha.empty()) {
            sc.set_content_sha256(sha);
        }
        if (mj.contains("version") && mj["version"].is_object()) {
            const auto& v = mj["version"];
            if (sc.version().policy_version().empty()) {
                sc.mutable_version()->set_policy_version(
                    v.value("policy_version", ""));
            }
            if (sc.version().env_version().empty()) {
                sc.mutable_version()->set_env_version(
                    v.value("env_version", ""));
            }
            if (sc.version().git_sha().empty()) {
                sc.mutable_version()->set_git_sha(v.value("git_sha", ""));
            }
            if (sc.version().seed().empty()) {
                sc.mutable_version()->set_seed(v.value("seed", ""));
            }
        }
    }
    *out = std::move(sc);
    return common::Status::OK();
}

}  // namespace

RecordReceiver::RecordReceiver(std::string archive_root)
    : store_(std::move(archive_root)) {}

common::Status RecordReceiver::Validate(const std::string& episode_path,
                                        common::EpisodeSidecar* sidecar_out,
                                        std::string* mcap_path_out) {
    if (episode_path.empty()) {
        return common::Status::Error("empty episode_dir");
    }

    common::EpisodeSidecar sc;
    std::string mcap;

    // Layout 1: DataAgent / SnapshotWriter (<dir>/snapshot.mcap + sidecar.pb).
    const std::string snap_side = common::JoinPath(episode_path, "sidecar.pb");
    const std::string snap_mcap =
        common::JoinPath(episode_path, "snapshot.mcap");
    if (common::PathExists(snap_side) && common::PathExists(snap_mcap)) {
        if (!common::ReadProtoBinary(snap_side, &sc)) {
            return common::Status::Error("sidecar");
        }
        mcap = snap_mcap;
    } else if (FindRecorderMcap(episode_path, &mcap)) {
        // Layout 2: autoloop.recorder (<id>.mcap + <id>.sidecar.pb / <id>.manifest.json).
        auto st = LoadRecorderSidecar(mcap, &sc);
        if (!st.ok()) {
            return st;
        }
    } else {
        return common::Status::Error("sidecar");
    }

    if (sc.episode_id().empty() || sc.robot_id().empty()) {
        return common::Status::Error("missing provenance id");
    }
    if (!sc.admitted() || !robot::IsAdmitted(sc.version())) {
        return common::Status::Error("not admitted");
    }
    if (!VerifySidecarHash(sc, mcap)) {
        return common::Status::Error("hash");
    }
    if (sidecar_out != nullptr) {
        *sidecar_out = std::move(sc);
    }
    if (mcap_path_out != nullptr) {
        *mcap_path_out = std::move(mcap);
    }
    return common::Status::OK();
}

bool RecordReceiver::LoadPrivacyMetadata(const std::string& episode_path,
                                         PrivacyMetadata* meta) {
    if (episode_path.empty() || meta == nullptr) {
        return false;
    }
    std::vector<std::string> candidates;
    std::error_code ec;
    if (fs::is_regular_file(episode_path, ec)) {
        const fs::path p(episode_path);
        candidates.push_back((p.parent_path() / (p.stem().string() + ".privacy.json")).string());
        candidates.push_back((p.parent_path() / "privacy.json").string());
    } else {
        candidates.push_back(common::JoinPath(episode_path, "privacy.json"));
        std::string mcap;
        if (FindRecorderMcap(episode_path, &mcap)) {
            const fs::path p(mcap);
            candidates.push_back((p.parent_path() / (p.stem().string() + ".privacy.json")).string());
        }
    }
    for (const auto& path : candidates) {
        std::string content;
        if (!common::PathExists(path) || !common::ReadFile(path, &content)) {
            continue;
        }
        auto j = nlohmann::json::parse(content, nullptr, false);
        if (j.is_discarded() || !j.is_object()) {
            continue;
        }
        meta->contains_camera_frames = j.value("contains_camera_frames", false);
        meta->desensitized = j.value("desensitized", false);
        meta->face_blur_applied = j.value("face_blur_applied", false);
        meta->plate_blur_applied = j.value("plate_blur_applied", false);
        meta->privacy_policy_version = j.value("privacy_policy_version", "");
        meta->expected_frame_sha256 = j.value("expected_frame_sha256", "");
        meta->attestation_sha256 = j.value("attestation_sha256", "");
        return true;
    }
    return false;
}

common::Status RecordReceiver::Ingest(const std::string& episode_path,
                                      const PrivacyMetadata* privacy_override,
                                      bool require_plate_blur) {
    common::EpisodeSidecar sc;
    std::string mcap;
    auto st = Validate(episode_path, &sc, &mcap);
    if (!st.ok()) {
        return st;
    }

    PrivacyMetadata pmeta;
    bool check_privacy = false;
    if (privacy_override != nullptr) {
        pmeta = *privacy_override;
        check_privacy = true;
    } else if (LoadPrivacyMetadata(episode_path, &pmeta)) {
        check_privacy = true;
    }
    if (check_privacy) {
        PrivacyGate gate;
        const auto res = gate.Evaluate(pmeta, require_plate_blur);
        if (!res.compliant) {
            return common::Status::Error("privacy gate rejected: " + res.reason);
        }
    }

    std::error_code ec;
    const std::string src_dir = fs::is_regular_file(episode_path, ec)
                                    ? fs::path(episode_path).parent_path().string()
                                    : episode_path;
    return store_.Put(src_dir, sc);
}

}  // namespace cloud
}  // namespace autoloop
