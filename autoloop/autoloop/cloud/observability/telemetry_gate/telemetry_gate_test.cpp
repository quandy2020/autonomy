/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/observability/telemetry_gate/telemetry_gate.hpp"

#include <gtest/gtest.h>

TEST(TelemetryGate, DetectsOverflowAndHighDropRate) {
    autoloop::cloud::TelemetryGate gate;
    ASSERT_TRUE(gate.Init().ok());

    autoloop::cloud::FleetTelemetrySnapshot ok_snap{0.001, 0.001, 0.2, 0};
    EXPECT_TRUE(gate.Evaluate(ok_snap).healthy);

    autoloop::cloud::FleetTelemetrySnapshot bad_snap{0.05, 0.001, 0.2, 2};
    const auto d = gate.Evaluate(bad_snap);
    EXPECT_FALSE(d.healthy);
    EXPECT_NE(d.reason.find("drop_rate"), std::string::npos);
    EXPECT_NE(d.reason.find("buffer_overflow"), std::string::npos);
}
