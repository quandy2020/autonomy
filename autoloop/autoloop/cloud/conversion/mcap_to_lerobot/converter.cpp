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
 * @brief End-to-end MCAP -> LeRobot v2.1 converter: dual layout, PrivacyGate,
 *        strict causal alignment, Protobuf numeric decoding (Odom/Twist/IMU/Scan),
 *        and FFmpeg MP4 camera encoding.
 */

#include "cloud/conversion/mcap_to_lerobot/converter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <vector>

#ifdef AUTOLOOP_WITH_AUTOMSGS
#include "automsgs/msgs/geometry_msgs/twist.pb.h"
#include "automsgs/msgs/geometry_msgs/twist_stamped.pb.h"
#include "automsgs/msgs/nav_msgs/odometry.pb.h"
#include "automsgs/msgs/sensor_msgs/image.pb.h"
#include "automsgs/msgs/sensor_msgs/imu.pb.h"
#include "automsgs/msgs/sensor_msgs/laser_scan.pb.h"
#endif

#include "cloud/conversion/mcap_to_lerobot/clock_alignment.hpp"
#include "cloud/conversion/mcap_to_lerobot/parquet_writer.hpp"
#include "cloud/conversion/mcap_to_lerobot/video_encoder.hpp"
#include "cloud/ingestion/record_parser/channel_extractor.hpp"
#include "cloud/ingestion/record_parser/record_parser.hpp"
#include "cloud/ingestion/record_receiver/privacy_gate.hpp"
#include "cloud/ingestion/record_receiver/record_receiver.hpp"
#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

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

bool TryDecodeImu(const robot::Sample& sample, std::vector<double>* out) {
#ifdef AUTOLOOP_WITH_AUTOMSGS
    automsgs::msgs::sensor_msgs::Imu imu;
    if (imu.ParseFromArray(sample.payload.data(),
                           static_cast<int>(sample.payload.size())) &&
        imu.ByteSizeLong() > 0) {
        const auto& a = imu.linear_acceleration();
        const auto& g = imu.angular_velocity();
        std::vector<double> vec = {a.x(), a.y(), a.z(), g.x(), g.y(), g.z()};
        if (AllFinite(vec)) {
            *out = std::move(vec);
            return true;
        }
    }
#else
    (void)sample;
    (void)out;
#endif
    return false;
}

bool TryDecodeLaserSummary(const robot::Sample& sample,
                           std::vector<double>* out) {
#ifdef AUTOLOOP_WITH_AUTOMSGS
    automsgs::msgs::sensor_msgs::LaserScan scan;
    if (!scan.ParseFromArray(sample.payload.data(),
                             static_cast<int>(sample.payload.size())) ||
        scan.ranges_size() == 0) {
        return false;
    }
    const double rmin = scan.range_min() > 0.0f ? scan.range_min() : 0.05;
    const double rmax = scan.range_max() > rmin ? scan.range_max() : 30.0;
    double min_r = rmax;
    double front_min = rmax;
    double left_min = rmax;
    double right_min = rmax;
    double sum_r = 0.0;
    size_t valid = 0;

    const int n = scan.ranges_size();
    for (int i = 0; i < n; ++i) {
        const double r = static_cast<double>(scan.ranges(i));
        if (!std::isfinite(r) || r < rmin || r > rmax) {
            continue;
        }
        ++valid;
        sum_r += r;
        if (r < min_r) min_r = r;
        const double ang = static_cast<double>(scan.angle_min()) +
                           static_cast<double>(i) *
                               static_cast<double>(scan.angle_increment());
        if (std::abs(ang) <= 0.52) {  // +-30 deg front sector.
            if (r < front_min) front_min = r;
        } else if (ang > 0.52) {
            if (r < left_min) left_min = r;
        } else {
            if (r < right_min) right_min = r;
        }
    }
    if (valid == 0) {
        return false;
    }
    const double mean_r = sum_r / static_cast<double>(valid);
    const double valid_ratio =
        static_cast<double>(valid) / static_cast<double>(n);
    std::vector<double> summary = {min_r,    mean_r,    front_min,
                                   left_min, right_min, valid_ratio};
    if (!AllFinite(summary)) {
        return false;
    }
    *out = std::move(summary);
    return true;
#else
    (void)sample;
    (void)out;
    return false;
#endif
}

bool TryDecodeImageToRgb24(const robot::Sample& sample, int* width_out,
                           int* height_out, std::vector<uint8_t>* rgb24) {
#ifdef AUTOLOOP_WITH_AUTOMSGS
    automsgs::msgs::sensor_msgs::Image img;
    if (!img.ParseFromArray(sample.payload.data(),
                            static_cast<int>(sample.payload.size())) ||
        img.width() == 0 || img.height() == 0 || img.data().empty()) {
        return false;
    }
    const int w = static_cast<int>(img.width());
    const int h = static_cast<int>(img.height());
    const size_t pixels = static_cast<size_t>(w) * static_cast<size_t>(h);
    const std::string& enc = img.encoding();
    const auto* src = reinterpret_cast<const uint8_t*>(img.data().data());
    const size_t sz = img.data().size();

    rgb24->resize(pixels * 3U);
    if (enc == "rgb8" || enc.empty()) {
        if (sz < pixels * 3U) return false;
        std::copy(src, src + pixels * 3U, rgb24->begin());
    } else if (enc == "bgr8") {
        if (sz < pixels * 3U) return false;
        for (size_t i = 0; i < pixels; ++i) {
            (*rgb24)[i * 3U + 0U] = src[i * 3U + 2U];
            (*rgb24)[i * 3U + 1U] = src[i * 3U + 1U];
            (*rgb24)[i * 3U + 2U] = src[i * 3U + 0U];
        }
    } else if (enc == "rgba8") {
        if (sz < pixels * 4U) return false;
        for (size_t i = 0; i < pixels; ++i) {
            (*rgb24)[i * 3U + 0U] = src[i * 4U + 0U];
            (*rgb24)[i * 3U + 1U] = src[i * 4U + 1U];
            (*rgb24)[i * 3U + 2U] = src[i * 4U + 2U];
        }
    } else if (enc == "mono8") {
        if (sz < pixels) return false;
        for (size_t i = 0; i < pixels; ++i) {
            (*rgb24)[i * 3U + 0U] = src[i];
            (*rgb24)[i * 3U + 1U] = src[i];
            (*rgb24)[i * 3U + 2U] = src[i];
        }
    } else {
        return false;
    }
    *width_out = w;
    *height_out = h;
    return true;
#else
    (void)sample;
    (void)width_out;
    (void)height_out;
    (void)rgb24;
    return false;
#endif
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
    std::string mcap_path;
    auto valid = RecordReceiver::Validate(episode_dir, &sidecar, &mcap_path);
    if (!valid.ok()) {
        return valid;
    }
    std::vector<robot::Sample> samples;
    RecordParser parser;
    auto parsed = parser.Parse(mcap_path.empty() ? episode_dir : mcap_path,
                               &samples);
    if (!parsed.ok()) {
        return parsed;
    }
    if (samples.empty()) {
        return common::Status::Error("empty episode");
    }

    const auto grouped = GroupByChannel(samples);

    // Fail-closed PrivacyGate enforcement whenever camera streams exist.
    bool has_camera = false;
    for (const auto& [ch, list] : grouped) {
        const std::string feat = mapping_.Resolve(ch);
        if (!list.empty() &&
            (feat.find("images") != std::string::npos ||
             ch.find("camera") != std::string::npos)) {
            has_camera = true;
            break;
        }
    }
    if (has_camera && options.require_privacy_attestation) {
        PrivacyMetadata pmeta;
        bool loaded = false;
        if (options.has_privacy_meta) {
            pmeta = options.privacy_meta;
            loaded = true;
        } else {
            loaded = RecordReceiver::LoadPrivacyMetadata(episode_dir, &pmeta);
        }
        if (!loaded) {
            return common::Status::Error(
                "privacy gate rejected: missing privacy metadata for camera episode");
        }
        // Cannot spoof contains_camera_frames=false when camera data exists.
        pmeta.contains_camera_frames = true;
        PrivacyGate gate;
        const auto res = gate.Evaluate(pmeta, options.require_plate_blur);
        if (!res.compliant) {
            return common::Status::Error("privacy gate rejected: " + res.reason);
        }
    }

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
            if (options.encode_mp4 && VideoEncoder::FfmpegAvailable()) {
                int vid_w = 0;
                int vid_h = 0;
                std::vector<std::vector<uint8_t>> rgb_frames;
                for (const auto& s : list) {
                    int w = 0, h = 0;
                    std::vector<uint8_t> rgb;
                    if (!TryDecodeImageToRgb24(s, &w, &h, &rgb)) {
                        continue;
                    }
                    if ((w % 2) != 0 || (h % 2) != 0) {
                        continue;
                    }
                    if (vid_w == 0) {
                        vid_w = w;
                        vid_h = h;
                    }
                    if (w == vid_w && h == vid_h) {
                        rgb_frames.push_back(std::move(rgb));
                    }
                }
                if (!rgb_frames.empty()) {
                    const std::string mp4_path = common::JoinPath(
                        common::JoinPath(
                            common::JoinPath(out_dir, "videos/chunk-000"),
                            feat),
                        "episode_000000.mp4");
                    const int fps_i =
                        std::max(1, static_cast<int>(std::round(
                                        options.fps > 0.0 ? options.fps : 10.0)));
                    auto est = video.EncodeRgbToMp4(mp4_path, vid_w, vid_h,
                                                    fps_i, rgb_frames);
                    if (!est.ok()) {
                        return est;
                    }
                }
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

            // Decode multi-modal numeric tensors for LeRobot v2.1 training.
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
            } else if (key == "observation.imu" ||
                       ch.find("imu") != std::string::npos) {
                std::vector<double> imu;
                if (TryDecodeImu(sample, &imu)) {
                    f.numeric_features["observation.imu"] = std::move(imu);
                }
            } else if (key == "observation.lidar" ||
                       ch.find("scan") != std::string::npos) {
                std::vector<double> lidar_sum;
                if (TryDecodeLaserSummary(sample, &lidar_sum)) {
                    f.numeric_features["observation.lidar_summary"] =
                        std::move(lidar_sum);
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
