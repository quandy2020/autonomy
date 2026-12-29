/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/data_agent/uploader/resumable_upload.hpp"
#include "robot/data_agent/uploader/upload_queue.hpp"

#include <filesystem>

#include <gtest/gtest.h>

#include "common/base/path_util.hpp"

TEST(UploadQueue, P0First) {
    autoloop::robot::UploadQueue q;
    q.Push({"/p3", autoloop::robot::Priority::kP3, 0});
    q.Push({"/p0", autoloop::robot::Priority::kP0, 0});
    autoloop::robot::UploadItem it;
    ASSERT_TRUE(q.Pop(&it));
    EXPECT_EQ(it.episode_dir, "/p0");
}

TEST(ResumableUpload, CopiesAtomicallyAndRespectsOffset) {
    const auto base =
        std::filesystem::temp_directory_path() / "autoloop_resume_test";
    std::filesystem::remove_all(base);
    const auto src = base / "src";
    const auto dst = base / "dst";
    std::filesystem::create_directories(src);
    ASSERT_TRUE(autoloop::common::WriteFile((src / "a.txt").string(), "alpha"));
    ASSERT_TRUE(autoloop::common::WriteFile((src / "b.txt").string(), "beta"));

    uint64_t off = 0;
    ASSERT_TRUE(
        autoloop::robot::ResumeCopy(src.string(), dst.string(), &off).ok());
    EXPECT_EQ(off, 2U);
    EXPECT_TRUE(std::filesystem::exists(dst / "a.txt"));
    EXPECT_TRUE(std::filesystem::exists(dst / "b.txt"));

    // Resume from offset=1 should succeed and keep files intact.
    off = 1;
    ASSERT_TRUE(
        autoloop::robot::ResumeCopy(src.string(), dst.string(), &off).ok());
    EXPECT_EQ(off, 2U);
}
