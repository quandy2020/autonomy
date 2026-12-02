/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file joy_component.hpp
 * @brief Standalone Autolink Component<> for JoyTeleop (isolated from sensors).
 */

#ifndef AUTODRIVER_JOY_JOY_COMPONENT_HPP_
#define AUTODRIVER_JOY_JOY_COMPONENT_HPP_

#include "autodriver/joy/joy_teleop.hpp"
#include "autolink/component/component.hpp"

namespace autodriver {
namespace joy {

/**
 * @class autodriver::joy::JoyComponent
 * @brief Zero-reader Autolink Component<> hosting JoyTeleop.
 *
 * Running JoyTeleop in its own Component keeps /cmd_vel teleop alive even if
 * a camera or lidar driver process restarts.
 */
class JoyComponent : public autolink::Component<> {
public:
  bool Init() override;

protected:
  void Clear() override;

private:
  JoyTeleop teleop_;
};

}  // namespace joy
}  // namespace autodriver

#endif  // AUTODRIVER_JOY_JOY_COMPONENT_HPP_
