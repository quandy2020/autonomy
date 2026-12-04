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

#ifndef AUTONOMY_PERCEPTION_UAST_TARGET_BRANCH_HPP_
#define AUTONOMY_PERCEPTION_UAST_TARGET_BRANCH_HPP_

#include <opencv2/core.hpp>

#include <string>
#include <vector>

namespace autonomy {
namespace perception {
namespace uast {

struct TargetDetection {
    bool valid = false;
    cv::Rect bbox;
    float score = 0.0f;
};

// Target-branch boundary from the UAST paper (RGB + target template ->
// response map -> bounding box). The released UAST checkpoint contains only
// the tracking/control network and no AlexNet target-branch weights, so this
// deployment ships a multi-scale NCC template matcher as the runnable
// implementation. An ONNX target branch can replace Detect() without touching
// the depth branch or the control network.
class TemplateTargetBranch {
public:
    bool LoadTemplate(const std::string& path, std::string* error);
    bool ready() const { return !template_gray_.empty(); }

    bool Detect(const cv::Mat& rgb_bgr, float threshold,
                TargetDetection* detection) const;

private:
    cv::Mat template_gray_;
};

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_UAST_TARGET_BRANCH_HPP_
