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

#ifndef AUTONOMY_PERCEPTION_YOLO_DETECTOR_COMPONENT_HPP_
#define AUTONOMY_PERCEPTION_YOLO_DETECTOR_COMPONENT_HPP_

#include "autonomy/perception/yolo_detector/engine/engine_component.hpp"

namespace autonomy {
namespace perception {
namespace yolo {

/** @brief RGB YOLO component. Enabled `tasks` in conf share one Proc(RGB). */
class YoloDetectorComponent final : public base::Component {
public:
    YoloDetectorComponent() = default;
};

}  // namespace yolo
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_YOLO_DETECTOR_COMPONENT_HPP_
