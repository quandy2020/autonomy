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
 * @file model_fetcher.hpp
 * @brief Copy a model artifact into the local registry root.
 */
#include <string>
#include "common/base/status.hpp"

namespace autoloop {
namespace robot {

common::Status FetchModel(const std::string& src, const std::string& dst,
                          const std::string& ca_cert_pem = "",
                          const std::string& client_cert_pem = "",
                          const std::string& client_key_pem = "");

}  // namespace robot
}  // namespace autoloop
