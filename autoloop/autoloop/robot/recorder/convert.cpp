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
 * @file convert.cpp
 * @brief MCAP to LeRobot v2.1 JSONL (odom + cmd_vel).
 */

#include "robot/recorder/convert.hpp"

#include <algorithm>
#include <fstream>
#include <sstream>

#include "nlohmann/json.hpp"

#include "autolink/common/file.hpp"
#include "robot/recorder/hash_chain.hpp"
#include "robot/recorder/mcap_writer.hpp"
#include "robot/recorder/signals.hpp"

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

std::string HexSha256File(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return {};
    }
    std::ostringstream ss;
    ss << in.rdbuf();
    const std::string raw = Sha256(ss.str());
    static const char* kHex = "0123456789abcdef";
    std::string hex;
    hex.resize(raw.size() * 2);
    for (size_t i = 0; i < raw.size(); ++i) {
        const auto b = static_cast<unsigned char>(raw[i]);
        hex[i * 2] = kHex[b >> 4];
        hex[i * 2 + 1] = kHex[b & 0xf];
    }
    return hex;
}

}  // namespace

bool ConvertMcapToLeRobot(const std::string& mcap_path,
                          const std::string& out_dir, double fps) {
    const auto msgs = RecoverMcap(mcap_path);
    if (msgs.empty()) {
        return false;
    }
    const auto meta = ReadMcapMetadata(mcap_path);
    const std::string episode_id =
        meta.count("episode_id") ? meta.at("episode_id") : "";
    const std::string robot_id =
        meta.count("robot_id") ? meta.at("robot_id") : "";
    const std::string content_sha256 = HexSha256File(mcap_path);

    std::vector<std::pair<int64_t, automsgs::msgs::geometry_msgs::Pose2D>> odoms;
    std::vector<std::pair<int64_t, automsgs::msgs::geometry_msgs::Twist>> actions;
    for (const auto& m : msgs) {
        Sample s;
        s.channel = m.topic;
        s.payload = m.payload;
        s.clock.set_monotonic_ns(static_cast<int64_t>(m.log_time_ns));
        if (m.topic.find("odom") != std::string::npos) {
            if (auto p = ParseOdom(s)) {
                odoms.push_back({s.clock.monotonic_ns(), *p});
            }
        }
        if (m.topic.find("cmd_vel") != std::string::npos) {
            if (auto tw = ParseTwist(s)) {
                actions.push_back({s.clock.monotonic_ns(), *tw});
            }
        }
    }
    if (actions.empty()) {
        return false;
    }
    std::stable_sort(
        odoms.begin(), odoms.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });
    std::stable_sort(
        actions.begin(), actions.end(),
        [](const auto& a, const auto& b) { return a.first < b.first; });

    const std::string meta_dir = out_dir + "/meta";
    const std::string chunk_dir = out_dir + "/data/chunk-000";
    autolink::common::EnsureDirectory(meta_dir);
    autolink::common::EnsureDirectory(chunk_dir);

    nlohmann::json info = {
        {"codebase_version", "v2.1"},
        {"robot_type", "autonomy"},
        {"episode_id", episode_id},
        {"robot_id", robot_id},
        {"content_sha256", content_sha256},
        {"note",
         "state is odom+cmd_vel; camera/BEV/policy tensors stay in the MCAP"},
        {"fps", fps > 0 ? fps : 10.0},
        {"total_episodes", 1},
        {"total_frames", static_cast<int>(actions.size())},
        {"features",
         {{"observation.state", {{"dtype", "float32"}, {"shape", {5}}}},
          {"action", {{"dtype", "float32"}, {"shape", {2}}}},
          {"timestamp", {{"dtype", "float32"}, {"shape", {1}}}},
          {"episode_index", {{"dtype", "int64"}, {"shape", {1}}}},
          {"frame_index", {{"dtype", "int64"}, {"shape", {1}}}},
          {"index", {{"dtype", "int64"}, {"shape", {1}}}},
          {"next.done", {{"dtype", "bool"}, {"shape", {1}}}}}},
    };
    autolink::common::SetStringToASCIIFile(info.dump(2) + "\n",
                                           meta_dir + "/info.json");
    {
        nlohmann::json ep = {{"episode_index", 0},
                             {"episode_id", episode_id},
                             {"robot_id", robot_id},
                             {"content_sha256", content_sha256},
                             {"length", static_cast<int>(actions.size())},
                             {"tasks", nlohmann::json::array({"navigate"})}};
        autolink::common::SetStringToASCIIFile(ep.dump() + "\n",
                                               meta_dir + "/episodes.jsonl");
    }
    autolink::common::SetStringToASCIIFile(
        nlohmann::json({{"task_index", 0}, {"task", "navigate"}}).dump() + "\n",
        meta_dir + "/tasks.jsonl");

    std::string frames;
    size_t oi = 0;
    const int64_t t0 = actions.front().first;
    for (size_t i = 0; i < actions.size(); ++i) {
        const auto& [t, tw] = actions[i];
        while (oi + 1 < odoms.size() && odoms[oi + 1].first <= t) {
            ++oi;
        }
        automsgs::msgs::geometry_msgs::Pose2D st;
        if (!odoms.empty()) {
            st = odoms[std::min(oi, odoms.size() - 1)].second;
        }
        const double ts =
            fps > 0 ? static_cast<double>(t - t0) / 1e9 : static_cast<double>(i) / 10.0;
        nlohmann::json row = {
            {"timestamp", ts},
            {"frame_index", static_cast<int>(i)},
            {"episode_index", 0},
            {"index", static_cast<int>(i)},
            {"task_index", 0},
            {"next.done", i + 1 == actions.size()},
            {"episode_id", episode_id},
            {"robot_id", robot_id},
            {"content_sha256", content_sha256},
            {"observation.state",
             {st.x(), st.y(), st.theta(), tw.linear().x(), tw.angular().z()}},
            {"action", {tw.linear().x(), tw.angular().z()}},
        };
        frames += row.dump();
        frames += '\n';
    }
    return autolink::common::SetStringToASCIIFile(
        frames, chunk_dir + "/episode_000000.jsonl");
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
