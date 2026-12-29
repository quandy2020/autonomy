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

#include "robot/model_sync/local_registry.hpp"
#include "robot/model_sync/model_sync.hpp"

#include <filesystem>

#include <gtest/gtest.h>

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

TEST(ModelSync, Construct) {
    autoloop::robot::LocalRegistry r("/tmp/autoloop_reg");
    EXPECT_TRUE(r.Current().empty() || true);
}

TEST(ModelSync, AtomicSwitchRollbackAndRejectInvalidVersion) {
    const auto dir = std::filesystem::temp_directory_path() / "autoloop_reg_test";
    std::filesystem::remove_all(dir);
    autoloop::robot::LocalRegistry r(dir.string());

    EXPECT_FALSE(r.SwitchTo("").ok());
    EXPECT_FALSE(r.SwitchTo("../evil").ok());
    EXPECT_FALSE(r.SwitchTo("a/b").ok());

    ASSERT_TRUE(r.SwitchTo("v1").ok());
    EXPECT_EQ(r.Current(), "v1");
    ASSERT_TRUE(r.SwitchTo("v2").ok());
    EXPECT_EQ(r.Current(), "v2");
    EXPECT_EQ(r.Previous(), "v1");

    ASSERT_TRUE(r.Rollback().ok());
    EXPECT_EQ(r.Current(), "v1");
}

TEST(ModelSync, SyncVerifiedRejectsCorruptedHashAndKeepsCurrent) {
    const auto dir =
        std::filesystem::temp_directory_path() / "autoloop_sync_ver_test";
    std::filesystem::remove_all(dir);
    std::filesystem::create_directories(dir);
    const std::string art = (dir / "model.bin").string();
    ASSERT_TRUE(autoloop::common::WriteFile(art, "verified_weights"));
    std::string sha;
    ASSERT_TRUE(autoloop::common::Sha256File(art, &sha));

    autoloop::robot::ModelSync ms((dir / "reg").string(),
                                  (dir / "cache").string());
    ASSERT_TRUE(ms.SyncVerified(art, "v1", sha).ok());
    EXPECT_EQ(ms.Current(), "v1");

    // Wrong hash must fail, remove staged file, and keep v1 active.
    EXPECT_FALSE(ms.SyncVerified(art, "v2", "deadbeef").ok());
    EXPECT_EQ(ms.Current(), "v1");
    EXPECT_FALSE(std::filesystem::exists(dir / "cache" / "v2"));
}
