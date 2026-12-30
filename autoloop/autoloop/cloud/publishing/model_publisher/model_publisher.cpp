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
 * @file model_publisher.cpp
 * @brief Gate-enforced, cryptographically signed atomic model publisher.
 */

#include "cloud/publishing/model_publisher/model_publisher.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <map>

#include "common/base/ed25519_util.hpp"
#include "common/base/hash_util.hpp"
#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool IsSafeVersion(const std::string& v) {
    return !v.empty() && v.find('/') == std::string::npos &&
           v.find('\\') == std::string::npos &&
           v.find("..") == std::string::npos;
}

bool HexEqual(const std::string& a, const std::string& b) {
    if (a.size() != b.size() || a.empty()) {
        return false;
    }
    std::string la = a;
    std::string lb = b;
    std::transform(la.begin(), la.end(), la.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    std::transform(lb.begin(), lb.end(), lb.begin(), [](unsigned char c) {
        return static_cast<char>(std::tolower(c));
    });
    return common::ConstantTimeEquals(la, lb);
}

}  // namespace

LocalEd25519Signer::LocalEd25519Signer(std::string key_id,
                                       std::string private_key_hex)
    : key_id_(std::move(key_id)),
      private_key_hex_(std::move(private_key_hex)) {}

common::Status LocalEd25519Signer::Sign(const std::string& canonical_payload,
                                        std::string* signature_hex) const {
    if (key_id_.empty() || private_key_hex_.empty() ||
        signature_hex == nullptr) {
        return common::Status::Error("invalid local ed25519 signer args");
    }
    if (!common::Ed25519SignHex(private_key_hex_, canonical_payload,
                                signature_hex)) {
        return common::Status::Error("ed25519 signing failed");
    }
    return common::Status::OK();
}

common::Status ModelPublisher::Init() {
    ok_ = true;
    return common::Status::OK();
}

std::string ModelPublisher::SignPayload(const std::string& version,
                                        const std::string& dataset_id,
                                        const std::string& sha256,
                                        const std::string& signing_key) {
    std::string lower_sha = sha256;
    std::transform(lower_sha.begin(), lower_sha.end(), lower_sha.begin(),
                   [](unsigned char c) {
                       return static_cast<char>(std::tolower(c));
                   });
    const std::string canonical =
        version + "|" + dataset_id + "|" + lower_sha;
    return common::HmacSha256Hex(signing_key, canonical);
}

common::Status ModelPublisher::Publish(const PublishRequest& req,
                                       std::string* published_artifact,
                                       std::string* out_signature) {
    if (!req.safety_ok || !req.regression_ok || !req.replay_ok) {
        return common::Status::Error("publish gate failed");
    }
    if (!IsSafeVersion(req.version) || req.src_artifact.empty() ||
        req.publish_root.empty() || req.expected_sha256.empty()) {
        return common::Status::Error("invalid publish request");
    }
    std::string actual_sha;
    if (!common::Sha256File(req.src_artifact, &actual_sha)) {
        return common::Status::Error("hash artifact failed");
    }
    if (!HexEqual(actual_sha, req.expected_sha256)) {
        return common::Status::Error("artifact sha256 mismatch");
    }
    const std::string ver_dir = common::JoinPath(req.publish_root, req.version);
    if (!common::EnsureDirectory(ver_dir)) {
        return common::Status::Error("mkdir publish dir");
    }
    const std::string dst_bin = common::JoinPath(ver_dir, "model.bin");
    const std::string tmp_bin = dst_bin + ".tmp";
    if (!common::CopyFile(req.src_artifact, tmp_bin)) {
        std::error_code ec;
        std::filesystem::remove(tmp_bin, ec);
        return common::Status::Error("copy artifact");
    }
    std::error_code ec;
    std::filesystem::rename(tmp_bin, dst_bin, ec);
    if (ec) {
        std::filesystem::remove(tmp_bin, ec);
        return common::Status::Error("rename artifact");
    }

    std::map<std::string, std::string> fields = {
        {"version", req.version},
        {"model_sha256", actual_sha},
        {"dataset_id", req.dataset_id},
        {"artifact", "model.bin"},
    };
    if (req.signer != nullptr) {
        const std::string canonical =
            req.version + "|" + req.dataset_id + "|" + actual_sha;
        std::string sig;
        auto sst = req.signer->Sign(canonical, &sig);
        if (!sst.ok() || sig.empty()) {
            return common::Status::Error("artifact signer failed: " +
                                         sst.message());
        }
        fields["key_id"] = req.signer->key_id();
        fields["signature_alg"] = req.signer->algorithm();
        fields["signature"] = sig;
        if (out_signature != nullptr) {
            *out_signature = sig;
        }
    } else if (!req.ed25519_private_key_hex.empty()) {
        const std::string canonical =
            req.version + "|" + req.dataset_id + "|" + actual_sha;
        std::string sig;
        if (!common::Ed25519SignHex(req.ed25519_private_key_hex, canonical,
                                    &sig)) {
            return common::Status::Error("ed25519 signing failed");
        }
        fields["signature_alg"] = "ed25519";
        fields["signature"] = sig;
        if (out_signature != nullptr) {
            *out_signature = sig;
        }
    } else if (!req.signing_key.empty()) {
        const std::string sig =
            SignPayload(req.version, req.dataset_id, actual_sha, req.signing_key);
        fields["signature_alg"] = "hmac-sha256";
        fields["signature"] = sig;
        if (out_signature != nullptr) {
            *out_signature = sig;
        }
    }
    const std::string manifest = common::JsonObject(fields) + "\n";
    const std::string man_path = common::JoinPath(ver_dir, "manifest.json");
    const std::string tmp_man = man_path + ".tmp";
    if (!common::WriteFile(tmp_man, manifest)) {
        return common::Status::Error("write manifest");
    }
    std::filesystem::rename(tmp_man, man_path, ec);
    if (ec) {
        std::filesystem::remove(tmp_man, ec);
        return common::Status::Error("rename manifest");
    }
    if (published_artifact != nullptr) {
        *published_artifact = dst_bin;
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
