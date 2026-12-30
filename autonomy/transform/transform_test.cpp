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

#include <cmath>
#include <string>

#include "autonomy/transform/tf2/buffer_core.h"
#include "gtest/gtest.h"

namespace autonomy {
namespace transform {
namespace tf2 {
namespace {

geometry_msgs::TransformStamped MakeTransform(
    const std::string& parent, const std::string& child, uint64_t stamp_ns,
    double tx, double ty, double tz, double qx = 0.0, double qy = 0.0,
    double qz = 0.0, double qw = 1.0) {
    geometry_msgs::TransformStamped tf;
    tf.header.frame_id = parent;
    tf.header.stamp = stamp_ns;
    tf.child_frame_id = child;
    tf.transform.translation.x = tx;
    tf.transform.translation.y = ty;
    tf.transform.translation.z = tz;
    tf.transform.rotation.x = qx;
    tf.transform.rotation.y = qy;
    tf.transform.rotation.z = qz;
    tf.transform.rotation.w = qw;
    return tf;
}

TEST(TransformBufferCoreTest, StaticTransformLookupAndInverse) {
    BufferCore buffer;
    ASSERT_TRUE(buffer.setTransform(
        MakeTransform("base_link", "lidar_link", 0, 0.3, -0.1, 0.5),
        "static_broadcaster", /*is_static=*/true));

    EXPECT_TRUE(buffer.canTransform("base_link", "lidar_link", 123456789ULL));
    const auto fwd =
        buffer.lookupTransform("base_link", "lidar_link", 123456789ULL);
    EXPECT_NEAR(fwd.transform.translation.x, 0.3, 1e-6);
    EXPECT_NEAR(fwd.transform.translation.y, -0.1, 1e-6);
    EXPECT_NEAR(fwd.transform.translation.z, 0.5, 1e-6);
    EXPECT_NEAR(fwd.transform.rotation.w, 1.0, 1e-6);

    const auto inv =
        buffer.lookupTransform("lidar_link", "base_link", 123456789ULL);
    EXPECT_NEAR(inv.transform.translation.x, -0.3, 1e-6);
    EXPECT_NEAR(inv.transform.translation.y, 0.1, 1e-6);
    EXPECT_NEAR(inv.transform.translation.z, -0.5, 1e-6);
}

TEST(TransformBufferCoreTest, ChainedFrameCompositionWithRotation) {
    BufferCore buffer;
    const uint64_t t = 1'000'000'000ULL;
    // Rotate +90 deg about Z from map -> odom, then translate +1m along odom X.
    const double s = std::sqrt(0.5);
    ASSERT_TRUE(buffer.setTransform(
        MakeTransform("map", "odom", t, 1.0, 2.0, 0.0, 0.0, 0.0, s, s), "slam",
        /*is_static=*/true));
    ASSERT_TRUE(buffer.setTransform(
        MakeTransform("odom", "base_link", t, 1.0, 0.0, 0.0), "odometry",
        /*is_static=*/false));

    ASSERT_TRUE(buffer.canTransform("map", "base_link", t));
    const auto map_to_base = buffer.lookupTransform("map", "base_link", t);
    // (1, 0, 0) rotated by +90 deg around Z is (0, 1, 0); + (1, 2, 0) = (1, 3, 0).
    EXPECT_NEAR(map_to_base.transform.translation.x, 1.0, 1e-5);
    EXPECT_NEAR(map_to_base.transform.translation.y, 3.0, 1e-5);
    EXPECT_NEAR(map_to_base.transform.translation.z, 0.0, 1e-5);
}

TEST(TransformBufferCoreTest, DynamicTransformInterpolation) {
    BufferCore buffer;
    const uint64_t t0 = 1'000'000'000ULL;
    const uint64_t t1 = 2'000'000'000ULL;
    const uint64_t t_mid = 1'500'000'000ULL;

    ASSERT_TRUE(buffer.setTransform(
        MakeTransform("odom", "base_link", t0, 0.0, 0.0, 0.0), "odometry"));
    ASSERT_TRUE(buffer.setTransform(
        MakeTransform("odom", "base_link", t1, 4.0, -2.0, 0.0), "odometry"));

    ASSERT_TRUE(buffer.canTransform("odom", "base_link", t_mid));
    const auto interp = buffer.lookupTransform("odom", "base_link", t_mid);
    EXPECT_NEAR(interp.transform.translation.x, 2.0, 1e-6);
    EXPECT_NEAR(interp.transform.translation.y, -1.0, 1e-6);
    EXPECT_NEAR(interp.transform.translation.z, 0.0, 1e-6);
}

TEST(TransformBufferCoreTest, MissingFrameAndClear) {
    BufferCore buffer;
    std::string err;
    EXPECT_FALSE(buffer.canTransform("map", "unknown_frame", 0, &err));
    EXPECT_FALSE(err.empty());

    ASSERT_TRUE(buffer.setTransform(
        MakeTransform("map", "base_link", 1'000'000'000ULL, 1.0, 0.0, 0.0),
        "test"));
    EXPECT_TRUE(buffer.canTransform("map", "base_link", 1'000'000'000ULL));

    buffer.clear();
    EXPECT_FALSE(buffer.canTransform("map", "base_link", 1'000'000'000ULL));
}

}  // namespace
}  // namespace tf2
}  // namespace transform
}  // namespace autonomy
