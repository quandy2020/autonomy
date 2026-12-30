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

#include "autonomy/sensor/internal/ordered_multi_queue.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace autonomy {
namespace sensor {
namespace {

class StubData final : public Data
{
public:
    StubData(std::string sensor_id, int64_t ticks)
        : Data(std::move(sensor_id)), time_(common::FromUniversal(ticks)) {}

    SensorDataType GetType() const override { return SensorDataType::kLaserScan; }
    Time GetTime() const override { return time_; }
    void Dispatch(SensorConsumer&) const override {}

private:
    Time time_;
};

std::unique_ptr<Data> MakeSample(const std::string& sensor_id, int64_t ticks) {
    return std::make_unique<StubData>(sensor_id, ticks);
}

TEST(OrderedMultiQueueTest, SingleQueueDispatchesImmediately) {
    OrderedMultiQueue queue;
    std::vector<int64_t> dispatched;
    const QueueKey key{"lidar"};
    queue.AddQueue(key, [&](std::unique_ptr<Data> data) {
        dispatched.push_back(common::ToUniversal(data->GetTime()));
    });

    queue.Add(key, MakeSample("lidar", 100));
    queue.Add(key, MakeSample("lidar", 200));
    EXPECT_EQ(dispatched, (std::vector<int64_t>{100, 200}));
    queue.Flush();
}

TEST(OrderedMultiQueueTest, MergesTwoQueuesChronologically) {
    OrderedMultiQueue queue;
    std::vector<std::pair<std::string, int64_t>> out;

    const QueueKey lidar{"lidar"};
    const QueueKey imu{"imu"};
    auto record = [&](std::unique_ptr<Data> data) {
        out.emplace_back(data->GetSensorId(),
                         common::ToUniversal(data->GetTime()));
    };
    queue.AddQueue(lidar, record);
    queue.AddQueue(imu, record);

    queue.Add(lidar, MakeSample("lidar", 100));
    queue.Add(imu, MakeSample("imu", 100));
    queue.Add(lidar, MakeSample("lidar", 200));
    queue.Add(imu, MakeSample("imu", 150));
    queue.Add(imu, MakeSample("imu", 250));
    queue.Flush();

    ASSERT_EQ(out.size(), 5u);
    for (size_t i = 1; i < out.size(); ++i) {
        EXPECT_LE(out[i - 1].second, out[i].second);
    }
    EXPECT_EQ(out[0].second, 100);
    EXPECT_EQ(out[2].first, "imu");
    EXPECT_EQ(out[2].second, 150);
    EXPECT_EQ(out[3].first, "lidar");
    EXPECT_EQ(out[3].second, 200);
    EXPECT_EQ(out[4].first, "imu");
    EXPECT_EQ(out[4].second, 250);
}

TEST(OrderedMultiQueueTest, ReportsBlockerUntilBothQueuesHaveData) {
    OrderedMultiQueue queue;
    std::vector<int64_t> out;
    const QueueKey a{"a"};
    const QueueKey b{"b"};
    auto record = [&](std::unique_ptr<Data> data) {
        out.push_back(common::ToUniversal(data->GetTime()));
    };
    queue.AddQueue(a, record);
    queue.AddQueue(b, record);

    queue.Add(a, MakeSample("a", 10));
    EXPECT_TRUE(out.empty());
    EXPECT_EQ(queue.GetBlocker().sensor_id, "b");

    queue.Add(b, MakeSample("b", 20));
    queue.Add(a, MakeSample("a", 30));
    queue.Flush();

    ASSERT_EQ(out.size(), 3u);
    EXPECT_EQ(out, (std::vector<int64_t>{10, 20, 30}));
}

TEST(OrderedMultiQueueTest, DropsStaleSamplesBeforeCommonStartTime) {
    OrderedMultiQueue queue;
    std::vector<std::pair<std::string, int64_t>> out;
    const QueueKey fast{"fast"};
    const QueueKey slow{"slow"};
    auto record = [&](std::unique_ptr<Data> data) {
        out.emplace_back(data->GetSensorId(),
                         common::ToUniversal(data->GetTime()));
    };
    queue.AddQueue(fast, record);
    queue.AddQueue(slow, record);

    // fast starts well before slow's first timestamp (100).
    // Samples 10 and 50 are superseded before common start time 100;
    // sample 90 (last before 100) is preserved once 110 arrives.
    queue.Add(fast, MakeSample("fast", 10));
    queue.Add(fast, MakeSample("fast", 50));
    queue.Add(fast, MakeSample("fast", 90));
    queue.Add(fast, MakeSample("fast", 110));
    queue.Add(slow, MakeSample("slow", 100));
    queue.Flush();

    ASSERT_EQ(out.size(), 3u);
    EXPECT_EQ(out[0], (std::pair<std::string, int64_t>{"fast", 90}));
    EXPECT_EQ(out[1], (std::pair<std::string, int64_t>{"slow", 100}));
    EXPECT_EQ(out[2], (std::pair<std::string, int64_t>{"fast", 110}));
}

TEST(OrderedMultiQueueTest, IgnoresUnregisteredQueue) {
    OrderedMultiQueue queue;
    int count = 0;
    queue.AddQueue(QueueKey{"known"}, [&](std::unique_ptr<Data>) { ++count; });
    queue.Add(QueueKey{"unknown"}, MakeSample("unknown", 42));
    EXPECT_EQ(count, 0);
    queue.Flush();
}

}  // namespace
}  // namespace sensor
}  // namespace autonomy
