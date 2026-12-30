/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/drivers/camera/camera_driver.hpp"

#include <gtest/gtest.h>

#include "common/base/automsgs_util.hpp"

TEST(CameraDriver, ValidatesFrameDropsAndAppliesRoiPrivacyBlur) {
    autoloop::robot::CameraDriver d;
    ASSERT_TRUE(d.Init(16, 16, 3, 100'000'000).ok());

    automsgs::msgs::sensor_msgs::Image f;
    autoloop::common::SetHeaderStampNs(f.mutable_header(), 1'000'000'000,
                                       "camera");
    f.set_width(16);
    f.set_height(16);
    f.set_encoding("rgb8");
    f.set_step(16 * 3);
    std::string pixels(16 * 16 * 3, '\0');
    for (size_t i = 0; i < pixels.size(); ++i) {
        pixels[i] = static_cast<char>((i * 37) & 0xFF);
    }
    f.set_data(pixels);
    ASSERT_TRUE(d.ValidateFrame(f, 1).ok());

    // Sequence jump 1 -> 4 means 2 dropped frames.
    autoloop::common::SetHeaderStampNs(f.mutable_header(), 1'033'000'000,
                                       "camera");
    ASSERT_TRUE(d.ValidateFrame(f, 4).ok());
    EXPECT_EQ(d.frames_dropped(), 2U);
    EXPECT_TRUE(d.IsHealthy(1'050'000'000));

    automsgs::msgs::sensor_msgs::RegionOfInterest roi;
    roi.set_x_offset(2);
    roi.set_y_offset(2);
    roi.set_width(8);
    roi.set_height(8);

    autoloop::robot::DesensitizedFrameAttestation att;
    ASSERT_TRUE(autoloop::robot::CameraDriver::DesensitizeRois(&f, {roi}, 4,
                                                               &att)
                    .ok());
    EXPECT_TRUE(att.applied);
    EXPECT_EQ(att.rois_blurred, 1U);
    EXPECT_EQ(att.raw_sha256.size(), 64U);
    EXPECT_EQ(att.blurred_sha256.size(), 64U);
    EXPECT_NE(att.raw_sha256, att.blurred_sha256);

    const size_t p0 = (2 * 16 + 2) * 3;
    const size_t p1 = (3 * 16 + 5) * 3;
    EXPECT_EQ(f.data()[p0], f.data()[p1]);
    EXPECT_EQ(f.data()[p0 + 1], f.data()[p1 + 1]);
    EXPECT_EQ(f.data()[p0 + 2], f.data()[p1 + 2]);
}
