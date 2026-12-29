/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/camera/camera_driver.hpp"

#include <gtest/gtest.h>

TEST(CameraDriver, ValidatesFrameDropsAndAppliesRoiPrivacyBlur) {
    autoloop::robot::CameraDriver d;
    ASSERT_TRUE(d.Init(16, 16, 3, 100'000'000).ok());

    autoloop::robot::CameraFrame f;
    f.mono_ns = 1'000'000'000;
    f.sequence = 1;
    f.width = 16;
    f.height = 16;
    f.channels = 3;
    f.pixels.resize(16 * 16 * 3);
    for (size_t i = 0; i < f.pixels.size(); ++i) {
        f.pixels[i] = static_cast<uint8_t>((i * 37) & 0xFF);
    }
    ASSERT_TRUE(d.ValidateFrame(f).ok());

    // Sequence jump 1 -> 4 means 2 dropped frames.
    f.mono_ns = 1'033'000'000;
    f.sequence = 4;
    ASSERT_TRUE(d.ValidateFrame(f).ok());
    EXPECT_EQ(d.frames_dropped(), 2U);
    EXPECT_TRUE(d.IsHealthy(1'050'000'000));

    autoloop::robot::DesensitizedFrameAttestation att;
    ASSERT_TRUE(autoloop::robot::CameraDriver::DesensitizeRois(
                    &f, {{2, 2, 8, 8}}, 4, &att)
                    .ok());
    EXPECT_TRUE(att.applied);
    EXPECT_EQ(att.rois_blurred, 1U);
    EXPECT_EQ(att.raw_sha256.size(), 64U);
    EXPECT_EQ(att.blurred_sha256.size(), 64U);
    EXPECT_NE(att.raw_sha256, att.blurred_sha256);

    // Every pixel in the first 4x4 block inside ROI (2..5, 2..5) must share averaged RGB.
    const size_t p0 = (2 * 16 + 2) * 3;
    const size_t p1 = (3 * 16 + 5) * 3;
    EXPECT_EQ(f.pixels[p0], f.pixels[p1]);
    EXPECT_EQ(f.pixels[p0 + 1], f.pixels[p1 + 1]);
    EXPECT_EQ(f.pixels[p0 + 2], f.pixels[p1 + 2]);
}
