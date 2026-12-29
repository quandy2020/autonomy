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
 * @file semantic_segmenter.hpp
 * @brief L0 semantic obstacle classifier (free, static, dynamic, person-sized, unknown).
 */

#include <vector>

#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

enum class SemanticClass : int {
    kUnknown = 0,
    kFree = 1,
    kStaticStructure = 2,
    kDynamicAgent = 3,
    kPedestrianCandidate = 4,
};

struct SemanticLabel {
    SemanticClass cls{SemanticClass::kUnknown};
    double confidence{0.0};
};

class SemanticSegmenter {
public:
    common::Status Init();

    /**
     * @brief Classify an observed cluster using size (radius) and speed cues.
     */
    SemanticLabel Classify(double radius_m, double speed_mps) const;

    bool ok() const { return ok_; }

private:
    bool ok_{false};
};

}  // namespace robot
}  // namespace autoloop
