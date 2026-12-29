/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/diagnostics/monitor_bridge/monitor_bridge.hpp"

#include <gtest/gtest.h>

TEST(MonitorBridge, TracksCriticalAlertsAndClears) {
    autoloop::cloud::MonitorBridge mb;
    ASSERT_TRUE(mb.Init().ok());
    EXPECT_FALSE(mb.HasCriticalAlert());

    mb.Emit({autoloop::cloud::AlertSeverity::kWarn, "replay", "ep1", "drift"});
    EXPECT_FALSE(mb.HasCriticalAlert());
    mb.Emit({autoloop::cloud::AlertSeverity::kCritical, "safety", "ep2",
             "latch_set"});
    EXPECT_TRUE(mb.HasCriticalAlert());
    EXPECT_EQ(mb.Alerts().size(), 2U);

    mb.Clear();
    EXPECT_FALSE(mb.HasCriticalAlert());
    EXPECT_TRUE(mb.Alerts().empty());
}
