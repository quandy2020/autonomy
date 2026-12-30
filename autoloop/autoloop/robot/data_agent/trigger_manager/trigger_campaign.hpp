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
 * @file trigger_campaign.hpp
 * @brief Cloud-issued dynamic trigger campaigns with fleet quota, expiry, and pre/post clip window.
 */

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include "common/base/status.hpp"
#include "robot/data_agent/ring_buffer/ring_buffer.hpp"
#include "robot/data_agent/trigger_manager/trigger_types.hpp"

namespace autoloop {
namespace robot {

struct TriggerCampaignSpec {
    std::string campaign_id;
    std::string channel_match;  ///< Substring or exact channel name (empty = match by flag).
    uint16_t required_flag{0};
    Priority priority{Priority::kP2};
    uint32_t max_captures{10};     ///< Stop capturing once quota reached (0 = unlimited).
    double pre_window_sec{10.0};   ///< Pre-trigger retention window.
    double post_window_sec{5.0};   ///< Post-trigger capture window.
    int64_t expires_utc_ns{0};     ///< 0 = never expires.
    int64_t cooldown_ns{2'000'000'000};
};

struct CampaignMatch {
    std::string campaign_id;
    TriggerEvent event;
    double pre_window_sec{10.0};
    double post_window_sec{5.0};
};

/**
 * @brief Evaluates dynamically pushed cloud campaigns on the robot edge.
 *
 * Inspired by AD data-engine campaigns: once a campaign's quota is filled or
 * expired, the robot stops uploading redundant samples for that campaign.
 */
class TriggerCampaignManager {
public:
    common::Status UpsertCampaign(const TriggerCampaignSpec& spec);
    bool RemoveCampaign(const std::string& campaign_id);

    /// Parse {"campaigns":[{...}]} JSON payload and upsert all valid campaign specs.
    common::Status LoadFromJson(const std::string& json_body,
                                size_t* loaded_count = nullptr);

    /// Dynamically pull latest trigger campaigns from cloud HTTP(S)/mTLS /campaigns/latest.
    common::Status FetchFromUrl(const std::string& url,
                                size_t* loaded_count = nullptr,
                                const std::string& ca_cert_pem = "",
                                const std::string& client_cert_pem = "",
                                const std::string& client_key_pem = "");

    std::vector<CampaignMatch> Evaluate(const Sample& sample,
                                        int64_t now_utc_ns);
    uint32_t CapturedCount(const std::string& campaign_id) const;
    size_t ActiveCount(int64_t now_utc_ns) const;

private:
    struct Entry {
        TriggerCampaignSpec spec;
        uint32_t captured{0};
        int64_t last_fired_mono_ns{0};
    };

    mutable std::mutex mu_;
    std::unordered_map<std::string, Entry> campaigns_;
};

}  // namespace robot
}  // namespace autoloop
