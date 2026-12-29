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
 * @file video_encoder.cpp
 * @brief Deterministic video frame index writer for camera streams.
 */

#include "cloud/conversion/mcap_to_lerobot/video_encoder.hpp"

#include <filesystem>
#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

common::Status VideoEncoder::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status VideoEncoder::WriteFrameIndex(
    const std::string& out_dir, const std::string& feature_name,
    const std::vector<int64_t>& timestamps_ns,
    const std::vector<size_t>& frame_sizes, double fps) {
    if (out_dir.empty() || feature_name.empty() ||
        timestamps_ns.size() != frame_sizes.size()) {
        return common::Status::Error("invalid video index args");
    }
    const std::string dir =
        common::JoinPath(common::JoinPath(out_dir, "videos/chunk-000"),
                         feature_name);
    if (!common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir video dir");
    }
    std::ostringstream oss;
    const int64_t t0 = timestamps_ns.empty() ? 0 : timestamps_ns.front();
    for (size_t i = 0; i < timestamps_ns.size(); ++i) {
        const double ts =
            static_cast<double>(timestamps_ns[i] - t0) / 1e9;
        oss << "{\"frame_index\":" << i
            << ",\"monotonic_ns\":" << timestamps_ns[i]
            << ",\"timestamp\":" << ts
            << ",\"bytes\":" << frame_sizes[i] << "}\n";
    }
    const std::string idx = common::JoinPath(dir, "frames.jsonl");
    const std::string tmp = idx + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write video index");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, idx, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename video index");
    }
    std::ostringstream man;
    man << "{\"feature\":" << common::JsonString(feature_name)
        << ",\"frames\":" << timestamps_ns.size()
        << ",\"fps\":" << (fps > 0.0 ? fps : 10.0) << "}\n";
    if (!common::WriteFile(common::JoinPath(dir, "manifest.json"), man.str())) {
        return common::Status::Error("write video manifest");
    }
    ok_ = true;
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
