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
 * @file converter.cpp
 * @brief End-to-end MCAP episode to LeRobot v2.1 converter with numeric Protobuf tensor decoding.
 */

#include "cloud/conversion/mcap_to_lerobot/converter.hpp"

#include <cmath>
#include <map>
#include <vector>

#ifdef AUTOLOOP_WITH_AUTOMSGS
#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "automsgs/msgs/geometry_msgs/twist_stamped.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#endif

#include "cloud/conversion/mcap_to_lerobot/clock_alignment.hpp"
#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"
#include "cloud/conversion/mcap_to_lerobot/video_encoder.hpp"
#include "cloud/ingestion/record_parser/channel_extractor.hpp"
#include "cloud/ingestion/record_parser/record_parser.hpp"
#include "cloud/ingestion/record_receiver/record_receiver.hpp"
#include "common/base/hash_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

bool AllFinite(const std::vector<double>& v) {
    for (double x : v) {
        if (!std::isfinite(x)) return false;
    }
    return true;
}

bool TryDecodeState(const robot::Sample& sample, std::vector<double>* out) {
#ifdef AUTOLOOP_WITH_AUTOMSGS
    automsgs::msgs::nav_msgs::Odometry odom;
    if (odom.ParseFromArray(sample.payload.data(),
                            static_cast<int>(sample.payload.size())) &&
        odom.ByteSizeLong() > 0) {
        const auto& p = odom.pose().pose().pose().position();
        const auto& q = odom.pose().pose().pose().orientation();
        const double yaw =
            std::atan2(2.0 * (q.w() * q.z() + q.x() * q.y()),
                       1.0 - 2.0 * (q.y() * q.y() + q.z() * q.z()));
        const auto& tw = odom.twist().twist();
        std::vector<double> st = {p.x(), p.y(), yaw, tw.linear().x(),
                                  tw.angular().z()};
        if (AllFinite(st)) {
            *out = std::move(st);
            return true;
        }
    }
#else
    (void)sample;
    (void)out;
#endif
    return false;
}

bool TryDecodeAction(const robot::Sample& sample, std::vector<double>* out) {
#ifdef AUTOLOOP_WITH_AUTOMSGS
    if (sample.message_type.find("TwistStamped") != std::string::npos) {
        automsgs::msgs::geometry_msgs::TwistStamped ts;
        if (ts.ParseFromArray(sample.payload.data(),
                              static_cast<int>(sample.payload.size())) &&
            ts.ByteSizeLong() > 0) {
            std::vector<double> act = {ts.twist().linear().x(),
                                       ts.twist().angular().z()};
            if (AllFinite(act)) {
                *out = std::move(act);
                return true;
            }
        }
    }
    automsgs::msgs::geometry_msgs::Twist tw;
    if (tw.ParseFromArray(sample.payload.data(),
                          static_cast<int>(sample.payload.size())) &&
        tw.ByteSizeLong() > 0) {
        std::vector<double> act = {tw.linear().x(), tw.angular().z()};
        if (AllFinite(act)) {
            *out = std::move(act);
            return true;
        }
    }
#else
    (void)sample;
    (void)out;
#endif
    return false;
}

}  // namespace

common::Status Converter::Init() {
    auto st = mapping_.Init();
    if (!st.ok()) {
        return st;
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status Converter::ConvertEpisode(const std::string& episode_dir,
                                         const std::string& out_dir,
                                         const ConvertOptions& options) {
    if (!ok_) {
        auto st = Init();
        if (!st.ok()) {
            return st;
        }
    }
    common::EpisodeSidecar sidecar;
    auto valid = RecordReceiver::Validate(episode_dir, &sidecar);
    if (!valid.ok()) {
        return valid;
    }
    std::vector<robot::Sample> samples;
    RecordParser parser;
    auto parsed = parser.Parse(episode_dir, &samples);
    if (!parsed.ok()) {
        return parsed;
    }
    if (samples.empty()) {
        return common::Status::Error("empty episode");
    }

    const auto grouped = GroupByChannel(samples);
    std::string ref_ch = options.reference_channel;
    if (grouped.find(ref_ch) == grouped.end()) {
        ref_ch = grouped.begin()->first;
    }
    const auto& ref_samples = grouped.at(ref_ch);
    std::vector<int64_t> ref_times;
    ref_times.reserve(ref_samples.size());
    for (const auto& s : ref_samples) {
        ref_times.push_back(s.clock.mono_ns());
    }
    if (!ClockAlignment::IsMonotonic(ref_times)) {
        return common::Status::Error("non-monotonic reference timestamps");
    }

    std::map<std::string, std::vector<int64_t>> aligned_indices;
    VideoEncoder video;
    video.Init();
    for (const auto& [ch, list] : grouped) {
        std::vector<int64_t> times;
        std::vector<size_t> sizes;
        times.reserve(list.size());
        sizes.reserve(list.size());
        for (const auto& s : list) {
            times.push_back(s.clock.mono_ns());
            sizes.push_back(s.payload.size());
        }
        aligned_indices[ch] =
            options.causal_only
                ? ClockAlignment::AlignCausal(ref_times, times,
                                              options.max_skew_ns)
                : ClockAlignment::AlignNearest(ref_times, times,
                                               options.max_skew_ns);
        const std::string feat = mapping_.Resolve(ch);
        if (feat.find("images") != std::string::npos) {
            auto vst =
                video.WriteFrameIndex(out_dir, feat, times, sizes, options.fps);
            if (!vst.ok()) {
                return vst;
            }
        }
    }

    std::vector<LeRobotFrame> frames;
    frames.reserve(ref_samples.size());
    const int64_t t0 = ref_times.front();
    for (size_t i = 0; i < ref_samples.size(); ++i) {
        LeRobotFrame f;
        f.frame_index = static_cast<int64_t>(i);
        f.episode_index = 0;
        f.timestamp_sec = static_cast<double>(ref_times[i] - t0) / 1e9;
        f.episode_id = sidecar.episode_id();
        f.robot_id = sidecar.robot_id();
        f.content_sha256 = sidecar.content_sha256();
        for (const auto& [ch, idx_list] : aligned_indices) {
            const int64_t idx = idx_list[i];
            if (idx < 0) {
                continue;
            }
            const std::string feat = mapping_.Resolve(ch);
            const std::string key = feat.empty() ? ch : feat;
            const auto& sample = grouped.at(ch)[static_cast<size_t>(idx)];
            f.features[key + ".sha256"] = common::Sha256Hex(sample.payload);
            f.features[key + ".bytes"] = std::to_string(sample.payload.size());

            // Decode numeric tensors directly for LeRobot v2.1 policy training.
            if (key == "observation.state" ||
                ch.find("odom") != std::string::npos) {
                std::vector<double> state;
                if (TryDecodeState(sample, &state)) {
                    f.numeric_features["observation.state"] = std::move(state);
                }
            } else if (key == "action" ||
                       ch.find("cmd_vel") != std::string::npos) {
                std::vector<double> action;
                if (TryDecodeAction(sample, &action)) {
                    f.numeric_features["action"] = std::move(action);
                }
            }
        }
        frames.push_back(std::move(f));
    }

    ParquetWriter writer;
    auto wst = writer.Init();
    if (!wst.ok()) {
        return wst;
    }
    return writer.WriteEpisode(out_dir, sidecar.episode_id(),
                               sidecar.robot_id(), sidecar.content_sha256(),
                               options.fps, frames);
}

}  // namespace cloud
}  // namespace autoloop
