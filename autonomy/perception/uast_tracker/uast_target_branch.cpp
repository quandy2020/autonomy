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

#include "autonomy/perception/uast_tracker/uast_target_branch.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cmath>

namespace autonomy {
namespace perception {
namespace uast {

bool TemplateTargetBranch::LoadTemplate(const std::string& path,
                                        std::string* error) {
    template_gray_.release();
    if (path.empty()) {
        if (error != nullptr) *error = "target template path is empty";
        return false;
    }
    const cv::Mat image = cv::imread(path, cv::IMREAD_GRAYSCALE);
    if (image.empty()) {
        if (error != nullptr) *error = "cannot read target template: " + path;
        return false;
    }
    image.convertTo(template_gray_, CV_8U);
    return true;
}

bool TemplateTargetBranch::Detect(const cv::Mat& rgb_bgr, float threshold,
                                  TargetDetection* detection) const {
    if (detection == nullptr || !ready() || rgb_bgr.empty()) {
        return false;
    }
    detection->valid = false;
    cv::Mat gray;
    if (rgb_bgr.channels() == 3) {
        cv::cvtColor(rgb_bgr, gray, cv::COLOR_BGR2GRAY);
    } else {
        gray = rgb_bgr;
    }
    // The depth branch sees 160x96; keep the target branch on the same grid.
    cv::resize(gray, gray, cv::Size(160, 96), 0.0, 0.0, cv::INTER_AREA);

    float best_score = -1.0f;
    cv::Rect best_rect;
    for (float scale : {0.6f, 0.8f, 1.0f, 1.2f, 1.4f}) {
        cv::Mat scaled;
        cv::resize(template_gray_, scaled, cv::Size(), scale, scale,
                   cv::INTER_AREA);
        if (scaled.cols >= gray.cols || scaled.rows >= gray.rows ||
            scaled.cols < 4 || scaled.rows < 4) {
            continue;
        }
        cv::Mat response;
        cv::matchTemplate(gray, scaled, response, cv::TM_CCOEFF_NORMED);
        double score = 0.0;
        cv::Point location;
        cv::minMaxLoc(response, nullptr, &score, nullptr, &location);
        if (static_cast<float>(score) > best_score) {
            best_score = static_cast<float>(score);
            best_rect = cv::Rect(location.x, location.y, scaled.cols,
                                 scaled.rows);
        }
    }
    if (best_score < threshold || best_rect.area() <= 0) {
        return false;
    }
    detection->valid = true;
    detection->bbox = best_rect;
    detection->score = best_score;
    return true;
}

}  // namespace uast
}  // namespace perception
}  // namespace autonomy
