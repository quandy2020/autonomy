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

#include "autonomy/sensor/internal/sensor_collator.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

#include "autonomy/sensor/dispatchable.hpp"

namespace autonomy {
namespace sensor {
namespace {

void SetStamp(automsgs::msgs::std_msgs::Header* header, int32_t sec,
              uint32_t nanosec, const std::string& frame_id) {
    header->mutable_stamp()->set_sec(sec);
    header->mutable_stamp()->set_nanosec(nanosec);
    header->set_frame_id(frame_id);
}

TEST(SensorCollatorTest, TimeFromHeaderConvertsUnixEpochWithoutOverflow) {
    automsgs::msgs::std_msgs::Header header;
    SetStamp(&header, 1700000000, 250000000, "base_link");
    const int64_t expected_ticks =
        (1700000000LL + common::kUtsEpochOffsetFromUnixEpochInSeconds) *
            10000000LL +
        2500000LL;
    EXPECT_EQ(common::ToUniversal(TimeFromHeader(header)), expected_ticks);
}

TEST(SensorCollatorTest, OdometryBypassesQueueAndDispatchesImmediately) {
    int odom_count = 0;
    std::string last_frame;
    SensorConsumer consumer;
    consumer.on_odometry = [&](const OdometryData& odom) {
        ++odom_count;
        last_frame = odom.header().frame_id();
    };

    SensorCollator collator(consumer);
    OdometryData odom;
    SetStamp(odom.mutable_header(), 10, 0, "odom");
    collator.AddSensorData(MakeOdometryData(odom));

    EXPECT_EQ(odom_count, 1);
    EXPECT_EQ(last_frame, "odom");
    collator.Flush();
}

TEST(SensorCollatorTest, MergeSortsMultipleSensorsAndDispatchesToConsumer) {
    int laser_count = 0;
    int range_count = 0;
    SensorConsumer consumer;
    consumer.on_laser_scan = [&](const LaserScanData&) { ++laser_count; };
    consumer.on_range = [&](const RangeData&) { ++range_count; };

    std::vector<std::pair<std::string, int64_t>> order;
    SensorCollator collator(consumer);
    collator.SetDispatchCallback(
        [&](const std::string& sensor_id, std::unique_ptr<Data> data) {
            order.emplace_back(sensor_id, common::ToUniversal(data->GetTime()));
            data->Dispatch(consumer);
        });

    LaserScanData scan1;
    SetStamp(scan1.mutable_header(), 100, 0, "laser");
    RangeData range1;
    SetStamp(range1.mutable_header(), 101, 0, "sonar");
    LaserScanData scan2;
    SetStamp(scan2.mutable_header(), 102, 0, "laser");
    RangeData range2;
    SetStamp(range2.mutable_header(), 103, 0, "sonar");

    collator.AddSensorData(MakeLaserScanData(scan1));
    collator.AddSensorData(MakeRangeData(range1));
    collator.AddSensorData(MakeLaserScanData(scan2));
    collator.AddSensorData(MakeRangeData(range2));
    collator.AddSensorData(nullptr);  // Must be ignored safely.
    collator.Flush();

    ASSERT_EQ(order.size(), 4u);
    EXPECT_EQ(order[0].first, "laser");
    EXPECT_EQ(order[1].first, "sonar");
    EXPECT_EQ(order[2].first, "laser");
    EXPECT_EQ(order[3].first, "sonar");
    for (size_t i = 1; i < order.size(); ++i) {
        EXPECT_LE(order[i - 1].second, order[i].second);
    }
    EXPECT_EQ(laser_count, 2);
    EXPECT_EQ(range_count, 2);
    collator.Flush();  // Second Flush must be a safe no-op.
}

TEST(SensorCollatorTest, IgnoresQueuedSensorWithoutCallback) {
    SensorConsumer consumer;
    SensorCollator collator(consumer);

    PointCloud2Data cloud;
    SetStamp(cloud.mutable_header(), 50, 0, "lidar_3d");
    collator.AddSensorData(MakePointCloud2Data(cloud));
    collator.Flush();
}

}  // namespace
}  // namespace sensor
}  // namespace autonomy
