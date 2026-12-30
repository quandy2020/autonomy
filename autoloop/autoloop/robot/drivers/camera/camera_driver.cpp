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
 * @file camera_driver.cpp
 * @brief L0 camera driver operating natively on automsgs::msgs::sensor_msgs::Image.
 */

#include "robot/drivers/camera/camera_driver.hpp"

#include <algorithm>
#include <array>
#include <cmath>

#include "common/base/automsgs_util.hpp"
#include "common/base/hash_util.hpp"

namespace autoloop {
namespace robot {
namespace {

automsgs::msgs::sensor_msgs::RegionOfInterest MakeRoi(uint32_t x, uint32_t y,
                                                      uint32_t w, uint32_t h) {
    automsgs::msgs::sensor_msgs::RegionOfInterest r;
    r.set_x_offset(x);
    r.set_y_offset(y);
    r.set_width(w);
    r.set_height(h);
    return r;
}

}  // namespace

std::vector<DetectedSensitiveRoi> HeuristicPrivacyDetector::Detect(
    const automsgs::msgs::sensor_msgs::Image& frame) const {
    std::vector<DetectedSensitiveRoi> out;
    const uint32_t ch = common::ImageEncodingChannels(frame.encoding());
    if (frame.width() < 8 || frame.height() < 8 || ch < 3) {
        return out;
    }
    const size_t expected = static_cast<size_t>(frame.width()) *
                            static_cast<size_t>(frame.height()) *
                            static_cast<size_t>(ch);
    if (frame.data().size() != expected) {
        return out;
    }
    const auto* px = reinterpret_cast<const uint8_t*>(frame.data().data());
    const bool is_bgr =
        (frame.encoding() == "bgr8" || frame.encoding() == "bgra8");

    // 1. Skin-tone YCbCr cluster scan (Chai & Ngan 1999: Cb in [77,127], Cr in [133,173]).
    uint32_t min_fx = frame.width(), min_fy = frame.height();
    uint32_t max_fx = 0, max_fy = 0;
    uint64_t skin_px = 0;
    for (uint32_t y = 0; y < frame.height(); ++y) {
        const size_t row = static_cast<size_t>(y) * frame.width() * ch;
        for (uint32_t x = 0; x < frame.width(); ++x) {
            const size_t idx = row + static_cast<size_t>(x) * ch;
            const double r = is_bgr ? px[idx + 2] : px[idx];
            const double g = px[idx + 1];
            const double b = is_bgr ? px[idx] : px[idx + 2];
            const double cb = 128.0 - 0.168736 * r - 0.331264 * g + 0.5 * b;
            const double cr = 128.0 + 0.5 * r - 0.418688 * g - 0.081312 * b;
            if (cb >= 77.0 && cb <= 127.0 && cr >= 133.0 && cr <= 173.0 &&
                r > 60.0) {
                min_fx = std::min(min_fx, x);
                min_fy = std::min(min_fy, y);
                max_fx = std::max(max_fx, x);
                max_fy = std::max(max_fy, y);
                ++skin_px;
            }
        }
    }
    if (skin_px >= 16U && max_fx > min_fx && max_fy > min_fy) {
        const uint32_t w = max_fx - min_fx + 1U;
        const uint32_t h = max_fy - min_fy + 1U;
        const double fill =
            static_cast<double>(skin_px) / static_cast<double>(w * h);
        if (w >= 4U && h >= 4U && fill >= 0.35) {
            out.push_back({MakeRoi(min_fx, min_fy, w, h), SensitiveKind::kFace,
                           std::min(0.95, 0.5 + 0.45 * fill)});
        }
    }

    // 2. High-contrast character-stroke band scan for license-plate candidates.
    struct RowEdgeSpan {
        uint32_t count{0};
        uint32_t min_x{0};
        uint32_t max_x{0};
    };
    std::vector<RowEdgeSpan> rows(frame.height());
    for (uint32_t y = 1; y + 1 < frame.height(); ++y) {
        const size_t row = static_cast<size_t>(y) * frame.width() * ch;
        uint32_t rmin = frame.width();
        uint32_t rmax = 0;
        uint32_t cnt = 0;
        for (uint32_t x = 1; x < frame.width(); ++x) {
            const size_t idx_l = row + static_cast<size_t>(x - 1) * ch;
            const size_t idx_r = row + static_cast<size_t>(x) * ch;
            const int lum_l = (px[idx_l] + px[idx_l + 1] + px[idx_l + 2]) / 3;
            const int lum_r = (px[idx_r] + px[idx_r + 1] + px[idx_r + 2]) / 3;
            if (std::abs(lum_r - lum_l) >= 90) {
                rmin = std::min(rmin, x);
                rmax = std::max(rmax, x);
                ++cnt;
            }
        }
        rows[y] = {cnt, rmin, rmax};
    }
    uint32_t y = 1;
    while (y + 1 < frame.height()) {
        if (rows[y].count < 4U) {
            ++y;
            continue;
        }
        const uint32_t y0 = y;
        uint32_t min_px = rows[y].min_x;
        uint32_t max_px = rows[y].max_x;
        uint64_t edge_px = 0;
        while (y + 1 < frame.height() && rows[y].count >= 4U) {
            min_px = std::min(min_px, rows[y].min_x);
            max_px = std::max(max_px, rows[y].max_x);
            edge_px += rows[y].count;
            ++y;
        }
        const uint32_t y1 = y - 1U;
        const uint32_t w = max_px > min_px ? (max_px - min_px + 1U) : 0U;
        const uint32_t h = y1 >= y0 ? (y1 - y0 + 1U) : 0U;
        const double aspect =
            static_cast<double>(w) / static_cast<double>(std::max(1U, h));
        if (edge_px >= 12U && w >= 8U && h >= 3U && aspect >= 1.8 &&
            aspect <= 8.0) {
            out.push_back({MakeRoi(min_px, y0, w, h),
                           SensitiveKind::kLicensePlate, 0.80});
        }
    }
    return out;
}

void CameraDriver::SetPrivacyDetector(
    std::shared_ptr<IPrivacyDetector> detector) {
    privacy_detector_ = std::move(detector);
}

common::Status CameraDriver::AutoDesensitize(
    automsgs::msgs::sensor_msgs::Image* frame, uint32_t block_size,
    DesensitizedFrameAttestation* attestation) const {
    if (frame == nullptr) {
        return common::Status::Error("null camera frame");
    }
    HeuristicPrivacyDetector fallback;
    const IPrivacyDetector& det =
        privacy_detector_ ? *privacy_detector_ : fallback;
    const auto detected = det.Detect(*frame);
    std::vector<automsgs::msgs::sensor_msgs::RegionOfInterest> rois;
    rois.reserve(detected.size());
    size_t faces = 0;
    size_t plates = 0;
    for (const auto& d : detected) {
        rois.push_back(d.roi);
        if (d.kind == SensitiveKind::kFace) {
            ++faces;
        } else {
            ++plates;
        }
    }
    auto st = DesensitizeRois(frame, rois, block_size, attestation);
    if (st.ok() && attestation != nullptr) {
        attestation->faces_blurred = faces;
        attestation->plates_blurred = plates;
        attestation->detector_version = det.Version();
    }
    return st;
}

common::Status CameraDriver::Init() {
    return Init(0, 0, 3, 200'000'000);
}

common::Status CameraDriver::Init(uint32_t expected_width,
                                  uint32_t expected_height, uint32_t channels,
                                  int64_t watchdog_timeout_ns) {
    if ((channels != 1 && channels != 3 && channels != 4) ||
        watchdog_timeout_ns <= 0) {
        return common::Status::Error("invalid camera config");
    }
    expected_width_ = expected_width;
    expected_height_ = expected_height;
    expected_channels_ = channels;
    watchdog_timeout_ns_ = watchdog_timeout_ns;
    last_frame_ns_ = 0;
    last_seq_ = 0;
    frames_accepted_ = 0;
    frames_dropped_ = 0;
    ok_ = true;
    return common::Status::OK();
}

common::Status CameraDriver::ValidateFrame(
    const automsgs::msgs::sensor_msgs::Image& frame, uint64_t sequence) {
    if (!ok_) {
        return common::Status::Error("camera driver not initialized");
    }
    const uint32_t ch = common::ImageEncodingChannels(frame.encoding());
    if (frame.width() == 0 || frame.height() == 0 || ch == 0) {
        return common::Status::Error("invalid frame geometry");
    }
    if (expected_width_ > 0 && frame.width() != expected_width_) {
        return common::Status::Error("unexpected frame width");
    }
    if (expected_height_ > 0 && frame.height() != expected_height_) {
        return common::Status::Error("unexpected frame height");
    }
    if (expected_channels_ > 0 && ch != expected_channels_) {
        return common::Status::Error("unexpected channel count");
    }
    const size_t expected_bytes = static_cast<size_t>(frame.width()) *
                                  static_cast<size_t>(frame.height()) *
                                  static_cast<size_t>(ch);
    if (frame.data().size() != expected_bytes) {
        return common::Status::Error("pixel buffer size mismatch");
    }
    const int64_t stamp_ns = common::HeaderStampNs(frame.header());
    if (stamp_ns <= 0 || (last_frame_ns_ > 0 && stamp_ns < last_frame_ns_)) {
        return common::Status::Error("non-monotonic camera timestamp");
    }
    if (sequence > 0 && frames_accepted_ > 0 && sequence > last_seq_ + 1) {
        frames_dropped_ += (sequence - last_seq_ - 1);
    }
    last_frame_ns_ = stamp_ns;
    if (sequence > 0) {
        last_seq_ = sequence;
    }
    ++frames_accepted_;
    return common::Status::OK();
}

common::Status CameraDriver::DesensitizeRois(
    automsgs::msgs::sensor_msgs::Image* frame,
    const std::vector<automsgs::msgs::sensor_msgs::RegionOfInterest>& rois,
    uint32_t block_size, DesensitizedFrameAttestation* attestation) {
    if (frame == nullptr || frame->width() == 0 || frame->height() == 0) {
        return common::Status::Error("invalid camera frame");
    }
    const uint32_t ch = common::ImageEncodingChannels(frame->encoding());
    if (ch == 0) {
        return common::Status::Error("unsupported image encoding");
    }
    const size_t expected = static_cast<size_t>(frame->width()) *
                            static_cast<size_t>(frame->height()) *
                            static_cast<size_t>(ch);
    if (frame->data().size() != expected) {
        return common::Status::Error("pixel buffer size mismatch");
    }
    const uint32_t blk = std::max<uint32_t>(2U, block_size);
    auto* data = frame->mutable_data();
    const std::string raw_sha = common::Sha256Hex(
        reinterpret_cast<const uint8_t*>(data->data()), data->size());

    size_t blurred = 0;
    for (const auto& roi : rois) {
        const uint32_t x0 = std::min(roi.x_offset(), frame->width());
        const uint32_t y0 = std::min(roi.y_offset(), frame->height());
        const uint32_t x1 = std::min(x0 + roi.width(), frame->width());
        const uint32_t y1 = std::min(y0 + roi.height(), frame->height());
        if (x1 <= x0 || y1 <= y0) {
            continue;
        }
        for (uint32_t by = y0; by < y1; by += blk) {
            const uint32_t by_end = std::min(by + blk, y1);
            for (uint32_t bx = x0; bx < x1; bx += blk) {
                const uint32_t bx_end = std::min(bx + blk, x1);
                std::array<uint64_t, 4> sum{0, 0, 0, 0};
                uint64_t count = 0;
                for (uint32_t y = by; y < by_end; ++y) {
                    const size_t row_off =
                        static_cast<size_t>(y) * frame->width() * ch;
                    for (uint32_t x = bx; x < bx_end; ++x) {
                        const size_t idx = row_off + static_cast<size_t>(x) * ch;
                        for (uint32_t c = 0; c < ch; ++c) {
                            sum[c] += static_cast<uint8_t>((*data)[idx + c]);
                        }
                        ++count;
                    }
                }
                if (count == 0) {
                    continue;
                }
                std::array<uint8_t, 4> avg{0, 0, 0, 0};
                for (uint32_t c = 0; c < ch; ++c) {
                    avg[c] = static_cast<uint8_t>(sum[c] / count);
                }
                for (uint32_t y = by; y < by_end; ++y) {
                    const size_t row_off =
                        static_cast<size_t>(y) * frame->width() * ch;
                    for (uint32_t x = bx; x < bx_end; ++x) {
                        const size_t idx = row_off + static_cast<size_t>(x) * ch;
                        for (uint32_t c = 0; c < ch; ++c) {
                            (*data)[idx + c] = static_cast<char>(avg[c]);
                        }
                    }
                }
            }
        }
        ++blurred;
    }

    if (attestation != nullptr) {
        attestation->applied = true;
        attestation->rois_blurred = blurred;
        attestation->raw_sha256 = raw_sha;
        attestation->blurred_sha256 = common::Sha256Hex(
            reinterpret_cast<const uint8_t*>(data->data()), data->size());
    }
    return common::Status::OK();
}

bool CameraDriver::IsHealthy(int64_t now_mono_ns) const {
    return ok_ && last_frame_ns_ > 0 && now_mono_ns >= last_frame_ns_ &&
           (now_mono_ns - last_frame_ns_) <= watchdog_timeout_ns_;
}

}  // namespace robot
}  // namespace autoloop
