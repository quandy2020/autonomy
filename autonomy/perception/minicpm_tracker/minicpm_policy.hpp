/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_MINICPM_POLICY_HPP_
#define AUTONOMY_PERCEPTION_MINICPM_POLICY_HPP_

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace autonomy {
namespace common {
namespace network {
class Engine;
}
}  // namespace common
}  // namespace autonomy

namespace autonomy {
namespace perception {
namespace minicpm {

constexpr int kHistoryFrames = 31;
constexpr int kCoarsePerFrame = 4;
constexpr int kCoarseTokens = kHistoryFrames * kCoarsePerFrame;
constexpr int kFineTokens = 64;
constexpr int kFusedDim = 1536;
constexpr int kWaypoints = 8;

// MiniCPM-RobotTrack policy graph: text ids + 31x4 coarse tokens + 64 fine
// tokens -> 8 x [x, y, yaw] waypoints (fused MiniCPM4-0.5B backbone + head).
class MiniCpmPolicy {
public:
    MiniCpmPolicy();
    ~MiniCpmPolicy();

    bool Load(const std::string& onnx_path, const std::string& backend,
              std::string* error);

    bool Infer(const std::vector<int64_t>& input_ids,
               const std::vector<float>& coarse, const std::vector<float>& fine,
               std::array<float, kWaypoints * 3>* waypoints,
               std::string* error);

private:
    std::shared_ptr<common::network::Engine> engine_;
};

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_MINICPM_POLICY_HPP_
