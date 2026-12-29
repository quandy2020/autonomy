/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "cloud/observability/log_ingestion/log_ingestion.hpp"

#include <gtest/gtest.h>

TEST(LogIngestion, ParsesLevelsAndCountsMalformed) {
    autoloop::cloud::LogIngestion ing;
    ASSERT_TRUE(ing.Init().ok());
    EXPECT_TRUE(ing.IngestLine(
        R"({"level":"INFO","event_code":"E001","episode_id":"ep1","message":"ok"})"));
    EXPECT_TRUE(ing.IngestLine(
        R"({"level":"WARN","event_code":"E002","episode_id":"ep1","message":"slow"})"));
    EXPECT_TRUE(ing.IngestLine(
        R"({"level":"ERROR","event_code":"E500","episode_id":"ep2","message":"crash"})"));
    EXPECT_FALSE(ing.IngestLine("not json"));

    const auto st = ing.Stats();
    EXPECT_EQ(st.total_lines, 4U);
    EXPECT_EQ(st.parsed, 3U);
    EXPECT_EQ(st.warnings, 1U);
    EXPECT_EQ(st.errors, 1U);
    EXPECT_EQ(st.malformed, 1U);
    ASSERT_EQ(ing.ErrorRecords().size(), 1U);
    EXPECT_EQ(ing.ErrorRecords()[0].episode_id, "ep2");
}
