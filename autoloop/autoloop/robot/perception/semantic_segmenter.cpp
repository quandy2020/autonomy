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
 * @file semantic_segmenter.cpp
 * @brief L0 semantic obstacle classifier.
 */

#include "robot/perception/semantic_segmenter.hpp"

#include <cmath>

namespace autoloop {
namespace robot {

common::Status SemanticSegmenter::Init() {
    ok_ = true;
    return common::Status::OK();
}

SemanticLabel SemanticSegmenter::Classify(double radius_m,
                                          double speed_mps) const {
    if (!ok_ || !std::isfinite(radius_m) || !std::isfinite(speed_mps) ||
        radius_m < 0.0 || speed_mps < 0.0) {
        return {SemanticClass::kUnknown, 0.0};
    }
    if (speed_mps >= 0.25) {
        if (radius_m >= 0.12 && radius_m <= 0.45 && speed_mps <= 3.0) {
            return {SemanticClass::kPedestrianCandidate, 0.85};
        }
        return {SemanticClass::kDynamicAgent, 0.80};
    }
    if (radius_m >= 0.05) {
        return {SemanticClass::kStaticStructure, 0.90};
    }
    return {SemanticClass::kFree, 0.50};
}

}  // namespace robot
}  // namespace autoloop
