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
 * @file camera_driver.hpp
 * @brief L0 camera driver operating natively on automsgs::msgs::sensor_msgs::Image
 *        and RegionOfInterest with pluggable privacy detection and pixelation blur.
 */

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "automsgs/msgs/sensor_msgs/image.pb.h"
#include "automsgs/msgs/sensor_msgs/region_of_interest.pb.h"
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

enum class SensitiveKind {
    kFace = 0,
    kLicensePlate = 1,
};

struct DetectedSensitiveRoi {
    automsgs::msgs::sensor_msgs::RegionOfInterest roi;
    SensitiveKind kind{SensitiveKind::kFace};
    double confidence{1.0};
};

struct DesensitizedFrameAttestation {
    bool applied{false};
    size_t rois_blurred{0};
    size_t faces_blurred{0};
    size_t plates_blurred{0};
    std::string detector_version;
    std::string raw_sha256;
    std::string blurred_sha256;
};

/**
 * @brief Pluggable L0 privacy ROI detector interface operating on automsgs Image.
 */
class IPrivacyDetector {
public:
    virtual ~IPrivacyDetector() = default;
    virtual std::string Version() const = 0;
    virtual std::vector<DetectedSensitiveRoi> Detect(
        const automsgs::msgs::sensor_msgs::Image& frame) const = 0;
};

/**
 * @brief Zero-dependency C++20 edge fallback detector (YCbCr skin-tone face clusters
 *        + high-contrast character-stroke license-plate bands).
 */
class HeuristicPrivacyDetector final : public IPrivacyDetector {
public:
    std::string Version() const override { return "heuristic-ycbcr-plate-v1"; }
    std::vector<DetectedSensitiveRoi> Detect(
        const automsgs::msgs::sensor_msgs::Image& frame) const override;
};

/**
 * @brief Adapter wrapping any external model inference callback (ONNX/TensorRT/NPU).
 */
class CallbackPrivacyDetector final : public IPrivacyDetector {
public:
    using DetectFn = std::function<std::vector<DetectedSensitiveRoi>(
        const automsgs::msgs::sensor_msgs::Image&)>;

    CallbackPrivacyDetector(std::string version, DetectFn fn)
        : version_(std::move(version)), fn_(std::move(fn)) {}
    std::string Version() const override { return version_; }
    std::vector<DetectedSensitiveRoi> Detect(
        const automsgs::msgs::sensor_msgs::Image& frame) const override {
        return fn_ ? fn_(frame) : std::vector<DetectedSensitiveRoi>{};
    }

private:
    std::string version_;
    DetectFn fn_;
};

class CameraDriver {
public:
    common::Status Init();
    common::Status Init(uint32_t expected_width, uint32_t expected_height,
                        uint32_t channels = 3,
                        int64_t watchdog_timeout_ns = 200'000'000);

    /// Attach a privacy detector (defaults to HeuristicPrivacyDetector if unset).
    void SetPrivacyDetector(std::shared_ptr<IPrivacyDetector> detector);

    /**
     * @brief Validate automsgs Image geometry, byte buffer length, and monotonic header stamp.
     */
    common::Status ValidateFrame(
        const automsgs::msgs::sensor_msgs::Image& frame, uint64_t sequence = 0);

    /**
     * @brief Run configured IPrivacyDetector on automsgs Image, blur all detected ROIs,
     *        and populate cryptographic SHA-256 + face/plate attestation for L2 PrivacyGate.
     */
    common::Status AutoDesensitize(
        automsgs::msgs::sensor_msgs::Image* frame, uint32_t block_size = 8,
        DesensitizedFrameAttestation* attestation = nullptr) const;

    /**
     * @brief Apply deterministic in-place pixelation blur over automsgs RegionOfInterest list.
     */
    static common::Status DesensitizeRois(
        automsgs::msgs::sensor_msgs::Image* frame,
        const std::vector<automsgs::msgs::sensor_msgs::RegionOfInterest>& rois,
        uint32_t block_size = 8,
        DesensitizedFrameAttestation* attestation = nullptr);

    bool IsHealthy(int64_t now_mono_ns) const;
    bool ok() const { return ok_; }
    uint64_t frames_accepted() const { return frames_accepted_; }
    uint64_t frames_dropped() const { return frames_dropped_; }

private:
    uint32_t expected_width_{0};
    uint32_t expected_height_{0};
    uint32_t expected_channels_{3};
    int64_t watchdog_timeout_ns_{200'000'000};
    int64_t last_frame_ns_{0};
    uint64_t last_seq_{0};
    uint64_t frames_accepted_{0};
    uint64_t frames_dropped_{0};
    bool ok_{false};
    std::shared_ptr<IPrivacyDetector> privacy_detector_;
};

}  // namespace robot
}  // namespace autoloop
