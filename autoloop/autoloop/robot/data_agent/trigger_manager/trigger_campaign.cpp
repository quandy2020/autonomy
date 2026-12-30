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

#include "nlohmann/json.hpp"

#ifdef AUTOLOOP_WITH_CURL
#include <curl/curl.h>
#endif

namespace autoloop {
namespace robot {
namespace {

#ifdef AUTOLOOP_WITH_CURL
size_t AppendStringCb(void* ptr, size_t size, size_t nmemb, void* userdata) {
    const size_t total = size * nmemb;
    static_cast<std::string*>(userdata)->append(static_cast<const char*>(ptr),
                                                total);
    return total;
}
#endif

Priority ParsePriority(const std::string& p) {
    if (p == "P0" || p == "PRIORITY_P0") return Priority::kP0;
    if (p == "P1" || p == "PRIORITY_P1") return Priority::kP1;
    if (p == "P3" || p == "PRIORITY_P3") return Priority::kP3;
    return Priority::kP2;
}

}  // namespace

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

common::Status TriggerCampaignManager::LoadFromJson(
    const std::string& json_body, size_t* loaded_count) {
    auto j = nlohmann::json::parse(json_body, nullptr, false);
    if (j.is_discarded() || !j.is_object() || !j.contains("campaigns") ||
        !j["campaigns"].is_array()) {
        return common::Status::Error("invalid campaign json");
    }
    size_t loaded = 0;
    for (const auto& item : j["campaigns"]) {
        if (!item.is_object()) continue;
        TriggerCampaignSpec spec;
        spec.campaign_id = item.value("campaign_id", "");
        spec.channel_match = item.value("channel_match", "");
        spec.required_flag =
            static_cast<uint16_t>(item.value("required_flag", 0));
        spec.priority = ParsePriority(item.value("priority", "P2"));
        spec.max_captures = item.value("max_captures", 10U);
        spec.pre_window_sec = item.value("pre_window_sec", 10.0);
        spec.post_window_sec = item.value("post_window_sec", 5.0);
        spec.expires_utc_ns = item.value("expires_utc_ns", 0LL);
        spec.cooldown_ns = item.value("cooldown_ns", 2'000'000'000LL);
        if (UpsertCampaign(spec).ok()) {
            ++loaded;
        }
    }
    if (loaded_count != nullptr) {
        *loaded_count = loaded;
    }
    return common::Status::OK();
}

common::Status TriggerCampaignManager::FetchFromUrl(
    const std::string& url, size_t* loaded_count,
    const std::string& ca_cert_pem, const std::string& client_cert_pem,
    const std::string& client_key_pem) {
#ifndef AUTOLOOP_WITH_CURL
    (void)url;
    (void)loaded_count;
    (void)ca_cert_pem;
    (void)client_cert_pem;
    (void)client_key_pem;
    return common::Status::Error("built without libcurl");
#else
    if (url.empty()) {
        return common::Status::Error("empty campaign url");
    }
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        return common::Status::Error("curl_easy_init failed");
    }
    std::string body;
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, AppendStringCb);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &body);
    curl_easy_setopt(curl, CURLOPT_FAILONERROR, 1L);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 5L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 15L);
    if (!ca_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, ca_cert_pem.c_str());
    }
    if (!client_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLCERT, client_cert_pem.c_str());
    }
    if (!client_key_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLKEY, client_key_pem.c_str());
    }
    const CURLcode rc = curl_easy_perform(curl);
    curl_easy_cleanup(curl);
    if (rc != CURLE_OK) {
        return common::Status::Error(std::string("fetch campaign failed: ") +
                                     curl_easy_strerror(rc));
    }
    return LoadFromJson(body, loaded_count);
#endif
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
