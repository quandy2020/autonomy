/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/publishing/model_registry/model_registry.hpp"

#include <filesystem>

#include <gtest/gtest.h>

TEST(ModelRegistry, RegisterPromoteDeprecateAndReload) {
    const auto path = (std::filesystem::temp_directory_path() /
                       "autoloop_model_reg.jsonl")
                          .string();
    std::error_code ec;
    std::filesystem::remove(path, ec);

    autoloop::cloud::ModelRegistry reg;
    ASSERT_TRUE(reg.Init(path).ok());
    EXPECT_FALSE(
        reg.Register({"../bad", "/tmp/m.bin", "sha", "ds1", "g1", "staging"})
            .ok());
    ASSERT_TRUE(
        reg.Register({"v1.0", "/tmp/m1.bin", "sha1", "ds1", "g1", "staging"})
            .ok());
    ASSERT_TRUE(reg.Promote("v1.0").ok());
    ASSERT_TRUE(reg.LatestPromoted().has_value());
    EXPECT_EQ(reg.LatestPromoted()->version, "v1.0");
    ASSERT_TRUE(reg.Save().ok());

    autoloop::cloud::ModelRegistry reloaded;
    ASSERT_TRUE(reloaded.Init(path).ok());
    ASSERT_TRUE(reloaded.LatestPromoted().has_value());
    EXPECT_EQ(reloaded.LatestPromoted()->model_sha256, "sha1");
    ASSERT_TRUE(reloaded.Deprecate("v1.0").ok());
    EXPECT_FALSE(reloaded.LatestPromoted().has_value());
}
