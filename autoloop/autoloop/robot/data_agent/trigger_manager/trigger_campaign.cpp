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
 * @file trigger_campaign.cpp
 * @brief Cloud-issued dynamic trigger campaigns with fleet quota, expiry, and pre/post clip window.
 */

#include "robot/data_agent/trigger_manager/trigger_campaign.hpp"

namespace autoloop {
namespace robot {

common::Status TriggerCampaignManager::UpsertCampaign(
    const TriggerCampaignSpec& spec) {
    if (spec.campaign_id.empty()) {
        return common::Status::Error("empty campaign_id");
    }
    if (spec.channel_match.empty() && spec.required_flag == 0) {
        return common::Status::Error("campaign requires channel or flag");
    }
    std::lock_guard<std::mutex> lock(mu_);
    auto& entry = campaigns_[spec.campaign_id];
    entry.spec = spec;
    return common::Status::OK();
}

bool TriggerCampaignManager::RemoveCampaign(const std::string& campaign_id) {
    std::lock_guard<std::mutex> lock(mu_);
    return campaigns_.erase(campaign_id) > 0;
}

std::vector<CampaignMatch> TriggerCampaignManager::Evaluate(
    const Sample& sample, int64_t now_utc_ns) {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<CampaignMatch> matches;
    for (auto& [id, entry] : campaigns_) {
        const auto& s = entry.spec;
        if (s.expires_utc_ns > 0 && now_utc_ns > s.expires_utc_ns) {
            continue;
        }
        if (s.max_captures > 0 && entry.captured >= s.max_captures) {
            continue;
        }
        if (s.required_flag != 0 && (sample.flags & s.required_flag) == 0) {
            continue;
        }
        if (!s.channel_match.empty() &&
            sample.channel.find(s.channel_match) == std::string::npos) {
            continue;
        }
        const int64_t mono = sample.clock.mono_ns();
        if (s.cooldown_ns > 0 && entry.last_fired_mono_ns > 0 &&
            mono >= entry.last_fired_mono_ns &&
            (mono - entry.last_fired_mono_ns) < s.cooldown_ns) {
            continue;
        }
        entry.last_fired_mono_ns = mono;
        ++entry.captured;

        CampaignMatch m;
        m.campaign_id = id;
        m.pre_window_sec = s.pre_window_sec;
        m.post_window_sec = s.post_window_sec;
        m.event.kind = TriggerKind::kManual;
        m.event.priority = s.priority;
        m.event.mono_ns = mono;
        m.event.reason = "campaign:" + id;
        matches.push_back(std::move(m));
    }
    return matches;
}

uint32_t TriggerCampaignManager::CapturedCount(
    const std::string& campaign_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = campaigns_.find(campaign_id);
    return it == campaigns_.end() ? 0 : it->second.captured;
}

size_t TriggerCampaignManager::ActiveCount(int64_t now_utc_ns) const {
    std::lock_guard<std::mutex> lock(mu_);
    size_t n = 0;
    for (const auto& [_, entry] : campaigns_) {
        const auto& s = entry.spec;
        if (s.expires_utc_ns > 0 && now_utc_ns > s.expires_utc_ns) {
            continue;
        }
        if (s.max_captures > 0 && entry.captured >= s.max_captures) {
            continue;
        }
        ++n;
    }
    return n;
}

}  // namespace robot
}  // namespace autoloop
