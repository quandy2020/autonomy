/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/data_agent/version_stamp/version_tuple.hpp"

#include <gtest/gtest.h>

TEST(VersionStamp, MissingAndPlaceholderNotAdmitted) {
    autoloop::common::VersionTuple t;
    EXPECT_FALSE(autoloop::robot::IsAdmitted(t));

    t.set_policy_version("p1");
    t.set_env_version("e1");
    t.set_git_sha("abc");
    t.set_seed("   ");
    EXPECT_FALSE(autoloop::robot::IsAdmitted(t));

    t.set_seed("unknown");
    EXPECT_FALSE(autoloop::robot::IsAdmitted(t));

    t.set_seed("42");
    EXPECT_TRUE(autoloop::robot::IsAdmitted(t));
}
