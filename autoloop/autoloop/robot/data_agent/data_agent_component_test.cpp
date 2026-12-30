/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/data_agent/data_agent_component.hpp"

#include <filesystem>

#include <gtest/gtest.h>

#include "robot/data_agent/safety_guard/safety_guard.hpp"

TEST(DataAgent, LatchOnly) {
    autoloop::robot::SafetyGuard g;
    EXPECT_FALSE(g.latched());
}

TEST(DataAgent, AsyncFlushDoesNotBlockSamplePathAndDrainsCleanly) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_da_async_test";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    autoloop::robot::DataAgentComponent agent(root.string(), "robot_async_1");
    agent.StartAsync(8);

    autoloop::robot::Sample odom;
    odom.channel = "/odom";
    odom.message_type = "nav_msgs.Odometry";
    odom.payload = "state_bytes";
    odom.clock.set_mono_ns(1'000'000'000);
    odom.clock.set_utc_ns(1'000'000'000);
    ASSERT_TRUE(agent.OnSample(std::move(odom)).ok());

    // Trigger a P0 takeover snapshot via kSampleTeleop.
    autoloop::robot::Sample teleop;
    teleop.channel = "/autonomy/task/teleop/goal";
    teleop.message_type = "teleop.Goal";
    teleop.payload = "takeover";
    teleop.flags = autoloop::robot::kSampleTeleop;
    teleop.clock.set_mono_ns(1'100'000'000);
    teleop.clock.set_utc_ns(1'100'000'000);
    ASSERT_TRUE(agent.OnSample(std::move(teleop)).ok());

    agent.DrainAsync();
    agent.StopAsync();
    EXPECT_EQ(agent.telemetry().Snapshot().snapshots_written(), 1U);
    EXPECT_EQ(agent.async_dropped_flushes(), 0U);
    std::filesystem::remove_all(root);
}

TEST(DataAgent, ConfigProtoAndDynamicCampaignTrigger) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_da_proto_camp_test";
    std::filesystem::remove_all(root);
    std::filesystem::create_directories(root);

    autoloop::common::DataAgentOptions opts;
    opts.set_record_root(root.string());
    opts.set_robot_id("robot_cfg_9");
    opts.set_ring_window_sec(5.0);
    opts.set_ring_max_bytes(16ULL * 1024ULL * 1024ULL);
    opts.set_async_flush(true);
    opts.set_max_pending_flushes(4);

    autoloop::robot::DataAgentComponent agent(opts);
    ASSERT_TRUE(
        agent.campaigns()
            .LoadFromJson(
                R"({"campaigns":[{"campaign_id":"edge_scan","channel_match":"/scan","priority":"P1","max_captures":2}]})")
            .ok());

    autoloop::robot::Sample scan;
    scan.channel = "/scan";
    scan.message_type = "automsgs.msgs.sensor_msgs.LaserScan";
    scan.payload = "scan_bytes";
    scan.clock.set_mono_ns(2'000'000'000);
    scan.clock.set_utc_ns(2'000'000'000);
    ASSERT_TRUE(agent.OnSample(std::move(scan)).ok());

    agent.DrainAsync();
    agent.StopAsync();
    EXPECT_EQ(agent.telemetry().Snapshot().snapshots_written(), 1U);
    EXPECT_EQ(agent.campaigns().CapturedCount("edge_scan"), 1U);
    std::filesystem::remove_all(root);
}
