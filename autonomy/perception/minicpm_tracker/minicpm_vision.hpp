/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#ifndef AUTONOMY_PERCEPTION_MINICPM_VISION_HPP_
#define AUTONOMY_PERCEPTION_MINICPM_VISION_HPP_

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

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

// DINOv3 ViT-S/16 (384 dims) + SigLIP so400m/14 (1152 dims) patch tokens,
// fused to 1536 dims on a 24x24 grid (576 tokens). Weights: DINOv3 from
// ModelScope, SigLIP from Hugging Face; both exported by
// scripts/export_vision_onnx.py.
class MiniCpmVision {
public:
    MiniCpmVision();
    ~MiniCpmVision();

    bool Load(const std::string& dino_onnx, const std::string& siglip_onnx,
              const std::string& backend, std::string* error);

    // Returns fused[576 * 1536] row-major (token-major).
    bool Encode(const cv::Mat& bgr, std::vector<float>* fused,
                std::string* error);

    // Preprocessing is exposed so tests can feed an exact tensor.
    static void Preprocess(const cv::Mat& bgr, std::vector<float>* dino_chw,
                           std::vector<float>* siglip_chw);

    bool EncodePreprocessed(const std::vector<float>& dino_chw,
                            const std::vector<float>& siglip_chw,
                            std::vector<float>* fused, std::string* error);

private:
    std::shared_ptr<common::network::Engine> dino_;
    std::shared_ptr<common::network::Engine> siglip_;
};

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_MINICPM_VISION_HPP_
