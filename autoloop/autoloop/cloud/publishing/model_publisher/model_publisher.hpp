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

#pragma once

/**
 * @file model_publisher.hpp
 * @brief Gate-enforced, cryptographically signed atomic model publisher.
 */

#include <functional>
#include <memory>
#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

/**
 * @brief Pluggable cryptographic artifact signer interface (local Ed25519, AWS KMS,
 *        HashiCorp Vault Transit, or PKCS#11 HSM).
 */
class IArtifactSigner {
public:
    virtual ~IArtifactSigner() = default;
    virtual std::string key_id() const = 0;
    virtual std::string algorithm() const = 0;
    virtual common::Status Sign(const std::string& canonical_payload,
                                std::string* signature_hex) const = 0;
};

/**
 * @brief Local OpenSSL Ed25519 signer bound to a versioned key_id for rotation.
 */
class LocalEd25519Signer final : public IArtifactSigner {
public:
    LocalEd25519Signer(std::string key_id, std::string private_key_hex);
    std::string key_id() const override { return key_id_; }
    std::string algorithm() const override { return "ed25519"; }
    common::Status Sign(const std::string& canonical_payload,
                        std::string* signature_hex) const override;

private:
    std::string key_id_;
    std::string private_key_hex_;
};

/**
 * @brief Adapter delegating signing to any external KMS/HSM/Vault RPC callback.
 */
class CallbackKmsSigner final : public IArtifactSigner {
public:
    using SignFn = std::function<common::Status(const std::string&, std::string*)>;
    CallbackKmsSigner(std::string key_id, std::string algorithm, SignFn fn)
        : key_id_(std::move(key_id)),
          algorithm_(std::move(algorithm)),
          fn_(std::move(fn)) {}
    std::string key_id() const override { return key_id_; }
    std::string algorithm() const override { return algorithm_; }
    common::Status Sign(const std::string& canonical_payload,
                        std::string* signature_hex) const override {
        return fn_ ? fn_(canonical_payload, signature_hex)
                   : common::Status::Error("null kms signer callback");
    }

private:
    std::string key_id_;
    std::string algorithm_;
    SignFn fn_;
};

struct PublishRequest {
    std::string version;
    std::string src_artifact;
    std::string expected_sha256;
    std::string dataset_id;
    std::string publish_root;
    std::string signing_key;              ///< Optional HMAC-SHA256 key.
    std::string ed25519_private_key_hex;  ///< Optional asymmetric Ed25519 private key (64 hex).
    std::shared_ptr<IArtifactSigner> signer;  ///< Optional KMS/HSM/versioned Ed25519 signer (takes priority).
    bool safety_ok{false};
    bool regression_ok{false};
    bool replay_ok{false};
};

class ModelPublisher {
public:
    common::Status Init();

    /**
     * @brief Compute canonical HMAC-SHA256 signature over (version|dataset_id|sha256).
     */
    static std::string SignPayload(const std::string& version,
                                   const std::string& dataset_id,
                                   const std::string& sha256,
                                   const std::string& signing_key);

    /**
     * @brief Enforce safety/regression/replay gates + SHA-256 + optional HMAC signature.
     */
    common::Status Publish(const PublishRequest& req,
                           std::string* published_artifact = nullptr,
                           std::string* out_signature = nullptr);

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
