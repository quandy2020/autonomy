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

    automsgs::msgs::diagnostic_msgs::DiagnosticStatus warn;
    warn.set_level(automsgs::msgs::diagnostic_msgs::DiagnosticStatus::WARN);
    warn.set_name("replay");
    warn.set_hardware_id("ep1");
    warn.set_message("drift");
    mb.Emit(warn);
    EXPECT_FALSE(mb.HasCriticalAlert());

    automsgs::msgs::diagnostic_msgs::DiagnosticStatus err;
    err.set_level(automsgs::msgs::diagnostic_msgs::DiagnosticStatus::ERROR);
    err.set_name("safety");
    err.set_hardware_id("ep2");
    err.set_message("latch_set");
    mb.Emit(err);
    EXPECT_TRUE(mb.HasCriticalAlert());
    EXPECT_EQ(mb.Snapshot().status_size(), 2);

    mb.Clear();
    EXPECT_FALSE(mb.HasCriticalAlert());
    EXPECT_EQ(mb.Snapshot().status_size(), 0);
}
