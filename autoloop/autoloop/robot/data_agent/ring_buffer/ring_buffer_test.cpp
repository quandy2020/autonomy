/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/data_agent/ring_buffer/ring_buffer.hpp"

#include <gtest/gtest.h>

TEST(RingBuffer, PushTakeAndByteBudgetEviction) {
    autoloop::robot::RingBuffer buf(2'000'000'000, 16);
    autoloop::robot::Sample s1;
    s1.channel = "/odom";
    s1.payload = std::string(10, 'a');
    s1.clock.set_mono_ns(1);
    buf.Push(std::move(s1));

    autoloop::robot::Sample s2;
    s2.channel = "/odom";
    s2.payload = std::string(10, 'b');
    s2.clock.set_mono_ns(2);
    buf.Push(std::move(s2));

    EXPECT_EQ(buf.size(), 1u);
    EXPECT_EQ(buf.bytes(), 10u);
    EXPECT_EQ(buf.dropped_count(), 1u);

    auto all = buf.TakeAll();
    EXPECT_EQ(all.size(), 1u);
    EXPECT_EQ(buf.size(), 0u);
    EXPECT_EQ(buf.bytes(), 0u);
}

TEST(RingBuffer, HandlesBackwardClockJumpAndSampleCap) {
    autoloop::robot::RingBuffer buf(10'000'000'000, 0, 2);
    for (int i = 1; i <= 3; ++i) {
        autoloop::robot::Sample s;
        s.channel = "/imu";
        s.payload = "p";
        s.clock.set_mono_ns(i * 1'000'000'000LL);
        buf.Push(std::move(s));
    }
    EXPECT_EQ(buf.size(), 2u);
    EXPECT_EQ(buf.dropped_count(), 1u);

    // Clock jumps backward from 3s to 1s -> flushes stale future entries cleanly.
    autoloop::robot::Sample jump;
    jump.channel = "/imu";
    jump.payload = "after_jump";
    jump.clock.set_mono_ns(1'000'000'000LL);
    buf.Push(std::move(jump));
    EXPECT_EQ(buf.clock_jump_count(), 1u);
    EXPECT_EQ(buf.size(), 1u);
}
