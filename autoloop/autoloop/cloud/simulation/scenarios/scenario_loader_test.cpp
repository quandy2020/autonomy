/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/simulation/scenarios/scenario_loader.hpp"

#include <filesystem>

#include <gtest/gtest.h>

#include "common/base/path_util.hpp"

TEST(ScenarioLoader, LoadsJsonlAndRejectsMissingSeed) {
    const auto path = (std::filesystem::temp_directory_path() /
                       "autoloop_scenarios.jsonl")
                          .string();
    ASSERT_TRUE(autoloop::common::WriteFile(
        path,
        R"({"scene_id":"s1","map_id":"m1","seed":"42","episode_path":"/ep1"})"
        "\n"
        R"({"scene_id":"s2","map_id":"m2","seed":"43","episode_path":"/ep2"})"
        "\n"));

    autoloop::cloud::ScenarioLoader loader;
    ASSERT_TRUE(loader.Init().ok());
    ASSERT_TRUE(loader.LoadJsonl(path).ok());
    ASSERT_EQ(loader.Scenarios().size(), 2U);
    EXPECT_EQ(loader.Scenarios()[0].scene_id, "s1");
    EXPECT_FALSE(loader.Add({"s3", "m3", "", ""}).ok());
}
