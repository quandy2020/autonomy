/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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

#include "autonomy/prediction/prediction_server.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>

namespace autonomy {
namespace prediction {
namespace {

TEST(PredictionServerTest, ConstructsAndDestroysWithDefaultOptions) {
    proto::PredictionOptions options;
    auto server = std::make_shared<PredictionServer>(options);
    ASSERT_NE(server, nullptr);
}

TEST(PredictionServerTest, OptionsProtobufRoundTrip) {
    proto::PredictionOptions original;
    std::string serialized;
    ASSERT_TRUE(original.SerializeToString(&serialized));

    proto::PredictionOptions parsed;
    ASSERT_TRUE(parsed.ParseFromString(serialized));
    EXPECT_EQ(parsed.ByteSizeLong(), original.ByteSizeLong());
}

}  // namespace
}  // namespace prediction
}  // namespace autonomy
