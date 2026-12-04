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

#ifndef AUTONOMY_PERCEPTION_UAST_NETWORK_HPP_
#define AUTONOMY_PERCEPTION_UAST_NETWORK_HPP_

#include <array>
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
namespace uast {

// Inputs are already preprocessed: depth is [1,1,96,160] in [0,1], mask is
// [1,1,24,40] binary, obs is [1,9,3,5] in the lattice frame. Outputs keep the
// [9,3,5] / [3,5] layout of UASTNetworkTrack.
class UastNetwork {
public:
    UastNetwork();
    ~UastNetwork();

    bool Load(const std::string& model_path, const std::string& backend,
              std::string* error);
    bool loaded() const { return engine_ != nullptr; }

    bool Infer(const std::vector<float>& depth, const std::vector<float>& mask,
               const std::vector<float>& obs,
               std::array<float, 9 * 3 * 5>* endstate,
               std::array<float, 3 * 5>* score, std::string* error);

    const std::string& last_error() const { return last_error_; }

private:
    std::shared_ptr<common::network::Engine> engine_;
    std::string last_error_;
};

}  // namespace uast
}  // namespace perception
}  // namespace autonomy

#endif  // AUTONOMY_PERCEPTION_UAST_NETWORK_HPP_
