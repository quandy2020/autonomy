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

#include "robot/data_agent/safety_guard/hardware_watchdog.hpp"
#include "robot/data_agent/safety_guard/safety_guard.hpp"

#include <gtest/gtest.h>

TEST(SafetyGuard, LatchHolds) {
    autoloop::robot::SafetyGuard g;
    g.Observe(true, false);
    EXPECT_TRUE(g.latched());
    g.Observe(false, false);
    EXPECT_TRUE(g.latched());
    g.Clear();
    EXPECT_FALSE(g.latched());
}

TEST(HardwareWatchdog, HeartbeatFeedAndFailClosedDeadlineTrip) {
    autoloop::robot::HardwareWatchdog wdt(100'000'000);  // 100 ms
    EXPECT_FALSE(wdt.IsTripped(1'000'000'000));
    ASSERT_TRUE(wdt.Feed(1'000'000'000).ok());
    EXPECT_FALSE(wdt.IsTripped(1'050'000'000));
    ASSERT_TRUE(wdt.Feed(1'080'000'000).ok());
    EXPECT_EQ(wdt.feed_count(), 2U);

    // Exceeding 100ms deadline latches tripped fail-closed.
    EXPECT_TRUE(wdt.IsTripped(1'250'000'000));
    EXPECT_FALSE(wdt.Feed(1'260'000'000).ok());

    wdt.Reset(1'300'000'000);
    EXPECT_FALSE(wdt.IsTripped(1'350'000'000));
}
