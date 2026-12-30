/*
 * Copyright 2026 The Openbot Authors (duyongquan)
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

#include "autonomy/common/yaml.hpp"

#include <string>
#include <vector>

#include "gtest/gtest.h"

namespace autonomy {
namespace common {
namespace {

TEST(CommonYamlTest, ParseNestedMapAndSequences) {
    const std::string doc = R"(
robot:
  name: turtlebot
  max_speed: 1.25
  enabled: true
  retries: 3
  waypoints:
    - [0.0, 0.0]
    - [1.5, -2.0]
)";
    const YAML::Node root = YAML::Load(doc);
    ASSERT_TRUE(root.IsMap());
    ASSERT_TRUE(root["robot"].IsMap());
    EXPECT_EQ(root["robot"]["name"].as<std::string>(), "turtlebot");
    EXPECT_NEAR(root["robot"]["max_speed"].as<double>(), 1.25, 1e-9);
    EXPECT_TRUE(root["robot"]["enabled"].as<bool>());
    EXPECT_EQ(root["robot"]["retries"].as<int>(), 3);
    EXPECT_EQ(root["robot"]["missing_key"].as<int>(42), 42);

    const YAML::Node wps = root["robot"]["waypoints"];
    ASSERT_TRUE(wps.IsSequence());
    ASSERT_EQ(wps.size(), 2u);
    EXPECT_NEAR(wps[1][0].as<double>(), 1.5, 1e-9);
    EXPECT_NEAR(wps[1][1].as<double>(), -2.0, 1e-9);
}

TEST(CommonYamlTest, MutateAndEmitRoundTrip) {
    YAML::Node node;
    node["planner"] = "navfn";
    node["tolerance"] = 0.25;
    node["layers"].push_back("static");
    node["layers"].push_back("obstacle");

    YAML::Emitter out;
    out << node;
    ASSERT_TRUE(out.good());

    const YAML::Node reloaded = YAML::Load(out.c_str());
    EXPECT_EQ(reloaded["planner"].as<std::string>(), "navfn");
    EXPECT_NEAR(reloaded["tolerance"].as<double>(), 0.25, 1e-9);
    ASSERT_EQ(reloaded["layers"].size(), 2u);
    EXPECT_EQ(reloaded["layers"][0].as<std::string>(), "static");
    EXPECT_EQ(reloaded["layers"][1].as<std::string>(), "obstacle");
}

TEST(CommonYamlTest, MissingFileThrowsBadFile) {
    EXPECT_THROW(YAML::LoadFile("/nonexistent/path/autonomy_missing.yaml"),
                 YAML::BadFile);
}

}  // namespace
}  // namespace common
}  // namespace autonomy
