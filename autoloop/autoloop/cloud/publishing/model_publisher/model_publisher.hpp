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
 * @brief Gate-enforced atomic model publisher for robot model_sync delivery.
 */

#include <string>

#include "common/base/status.hpp"

namespace autoloop {
namespace cloud {

struct PublishRequest {
    std::string version;
    std::string src_artifact;
    std::string expected_sha256;
    std::string dataset_id;
    std::string publish_root;
    bool safety_ok{false};
    bool regression_ok{false};
    bool replay_ok{false};
};

class ModelPublisher {
public:
    common::Status Init();

    /**
     * @brief Enforce safety/regression/replay gates + SHA-256 and publish atomically.
     */
    common::Status Publish(const PublishRequest& req,
                           std::string* published_artifact = nullptr);

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace cloud
}  // namespace autoloop
