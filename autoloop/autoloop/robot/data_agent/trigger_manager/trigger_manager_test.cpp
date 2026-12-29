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

#include "robot/data_agent/trigger_manager/trigger_campaign.hpp"
#include "robot/data_agent/trigger_manager/trigger_manager.hpp"

#include <gtest/gtest.h>

TEST(TriggerManager, RisingEdge) {
    autoloop::robot::TriggerManager m;
    m.AddRule(autoloop::robot::TriggerRule(
        autoloop::robot::TriggerKind::kTakeover,
        autoloop::robot::Priority::kP0,
        autoloop::robot::kSampleTeleop));
    autoloop::robot::Sample s;
    s.flags = autoloop::robot::kSampleTeleop;
    s.clock.set_mono_ns(1);
    auto a = m.Observe(s);
    EXPECT_EQ(a.size(), 1u);
    auto b = m.Observe(s);
    EXPECT_TRUE(b.empty());
}

TEST(TriggerCampaign, EnforcesQuotaExpiryAndCooldown) {
    autoloop::robot::TriggerCampaignManager mgr;
    autoloop::robot::TriggerCampaignSpec spec;
    spec.campaign_id = "camp_low_light";
    spec.channel_match = "/camera";
    spec.max_captures = 2;
    spec.expires_utc_ns = 10'000'000'000;
    spec.cooldown_ns = 1'000'000'000;
    ASSERT_TRUE(mgr.UpsertCampaign(spec).ok());

    autoloop::robot::Sample s;
    s.channel = "/camera/image_raw";
    s.clock.set_mono_ns(1'000'000'000);
    EXPECT_EQ(mgr.Evaluate(s, 5'000'000'000).size(), 1U);

    // Cooldown suppresses immediate repeat.
    s.clock.set_mono_ns(1'200'000'000);
    EXPECT_TRUE(mgr.Evaluate(s, 5'000'000'000).empty());

    // Second capture hits quota=2.
    s.clock.set_mono_ns(3'000'000'000);
    EXPECT_EQ(mgr.Evaluate(s, 5'000'000'000).size(), 1U);
    EXPECT_EQ(mgr.CapturedCount("camp_low_light"), 2U);
    EXPECT_EQ(mgr.ActiveCount(5'000'000'000), 0U);

    // Third capture is blocked by quota.
    s.clock.set_mono_ns(6'000'000'000);
    EXPECT_TRUE(mgr.Evaluate(s, 5'000'000'000).empty());
}
