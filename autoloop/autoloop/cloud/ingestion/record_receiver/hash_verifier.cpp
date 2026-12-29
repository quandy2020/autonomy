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

#include "cloud/ingestion/record_receiver/hash_verifier.hpp"

#include <algorithm>
#include <cctype>

#include "common/base/hash_util.hpp"

namespace autoloop {
namespace cloud {

bool VerifySidecarHash(const common::EpisodeSidecar& sc, const std::string& mcap_path) {
    if (sc.content_sha256().empty()) {
        return false;
    }
    std::string d;
    if (!common::Sha256File(mcap_path, &d) || d.empty()) {
        return false;
    }
    if (d.size() != sc.content_sha256().size()) {
        return false;
    }
    return std::equal(d.begin(), d.end(), sc.content_sha256().begin(),
                      [](char a, char b) {
                          return std::tolower(static_cast<unsigned char>(a)) ==
                                 std::tolower(static_cast<unsigned char>(b));
                      });
}

}  // namespace cloud
}  // namespace autoloop
