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

/**
 * @file prediction_server_test.cpp
 * @brief Unit tests for multi-modal prediction pipeline and behavior contract.
 */

#include "autonomy/prediction/prediction_server.hpp"
#include "autonomy/prediction/common/prediction_visualizer.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <numeric>
#include <string>

namespace autonomy {
namespace prediction {
namespace {

automsgs::msgs::nav_msgs::Agents MakeAgentsBatch(double timestamp, int id,
                                                   double x, double y,
                                                   double vx, double vy,
                                                   float radius = 0.2f) {
    automsgs::msgs::nav_msgs::Agents batch;
    batch.mutable_header()->set_frame_id("map");
    const auto sec = static_cast<int32_t>(std::floor(timestamp));
    const auto nsec =
        static_cast<uint32_t>(std::round((timestamp - sec) * 1e9));
    batch.mutable_header()->mutable_stamp()->set_sec(sec);
    batch.mutable_header()->mutable_stamp()->set_nanosec(nsec);
    auto* agent = batch.add_agents();
    agent->set_id(id);
    agent->set_radius(radius);
    agent->mutable_position()->mutable_position()->set_x(x);
    agent->mutable_position()->mutable_position()->set_y(y);
    agent->mutable_velocity()->mutable_linear()->set_x(vx);
    agent->mutable_velocity()->mutable_linear()->set_y(vy);
    return batch;
}

TEST(PredictionServerTest, ConstructsAndDestroysWithDefaultOptions) {
    proto::PredictionOptions options;
    auto server = std::make_shared<PredictionServer>(options);
    ASSERT_NE(server, nullptr);
    EXPECT_FALSE(server->IsHealthy(1.0));
}

TEST(PredictionServerTest, OptionsProtobufRoundTrip) {
    proto::PredictionOptions original = DefaultPredictionOptions();
    std::string serialized;
    ASSERT_TRUE(original.SerializeToString(&serialized));

    proto::PredictionOptions parsed;
    ASSERT_TRUE(parsed.ParseFromString(serialized));
    EXPECT_DOUBLE_EQ(parsed.stale_timeout_sec(), original.stale_timeout_sec());
    EXPECT_EQ(parsed.planning_frame(), "map");
}

TEST(PredictionServerTest, MultiModalPredictionAndHealthContract) {
    PredictionServer server(DefaultPredictionOptions());
    ASSERT_TRUE(
        server.UpdateAgents(MakeAgentsBatch(10.0, 42, 1.5, -1.8, 0.0, 1.0)));
    EXPECT_TRUE(server.IsHealthy(10.1));
    EXPECT_FALSE(server.IsHealthy(11.0));

    PredictionSnapshot snap;
    ASSERT_TRUE(server.Predict(10.1, 0.0, 0.0, snap));
    EXPECT_TRUE(snap.healthy);
    EXPECT_EQ(snap.frame_id, "map");
    EXPECT_DOUBLE_EQ(snap.observation_time, 10.0);
    ASSERT_EQ(snap.agents.size(), 1u);
    const auto& pred = snap.agents[0];
    EXPECT_EQ(pred.id, 42);
    ASSERT_EQ(pred.modes.size(), 4u);
    ASSERT_EQ(pred.weights.size(), 4u);
    const double sum =
        std::accumulate(pred.weights.begin(), pred.weights.end(), 0.0);
    EXPECT_NEAR(sum, 1.0, 1e-9);
    for (const auto& mode : pred.modes)
        EXPECT_EQ(mode.id(), 42);

    // Out-of-order timestamps must be rejected.
    EXPECT_FALSE(
        server.UpdateAgents(MakeAgentsBatch(9.5, 42, 1.5, -1.8, 0.0, 1.0)));

    // Stale query must report unhealthy and fail Predict().
    EXPECT_FALSE(server.Predict(11.0, 0.0, 0.0, snap));
    EXPECT_FALSE(snap.healthy);
}

TEST(PredictionServerTest, VelocitySmoothingAndTrackExpiration) {
    PredictionServer server(DefaultPredictionOptions());
    ASSERT_TRUE(
        server.UpdateAgents(MakeAgentsBatch(1.0, 1, 0.0, 0.0, 0.0, 0.0)));
    // Second frame with zero sensor velocity should infer finite-diff velocity.
    ASSERT_TRUE(
        server.UpdateAgents(MakeAgentsBatch(1.5, 1, 0.5, 0.0, 0.0, 0.0)));
    PredictionSnapshot snap;
    ASSERT_TRUE(server.Predict(1.5, 5.0, 0.0, snap));
    ASSERT_EQ(snap.agents.size(), 1u);
    EXPECT_GT(snap.agents[0].modes[0].velocity().linear().x(), 0.1);

    // Advance past history_window_sec (1.0 s) with a different agent ID.
    ASSERT_TRUE(
        server.UpdateAgents(MakeAgentsBatch(3.0, 2, 2.0, 2.0, 0.0, 0.0)));
    ASSERT_TRUE(server.Predict(3.0, 0.0, 0.0, snap));
    ASSERT_EQ(snap.agents.size(), 1u);
    EXPECT_EQ(snap.agents[0].id, 2);
    EXPECT_EQ(snap.agents[0].modes.size(), 1u);
}

TEST(PredictionServerTest, ClampsVelocitySpikesAndBuildsMarkers) {
    proto::PredictionOptions o = DefaultPredictionOptions();
    o.set_max_agent_speed(3.0);
    PredictionServer server(o);
    // Unrealistic 50 m/s tracker spike must be clamped to 3.0 m/s.
    ASSERT_TRUE(
        server.UpdateAgents(MakeAgentsBatch(5.0, 9, 1.0, 0.0, 50.0, 0.0)));
    PredictionSnapshot snap;
    ASSERT_TRUE(server.Predict(5.1, 0.0, 0.0, snap));
    ASSERT_EQ(snap.agents.size(), 1u);
    const auto& v = snap.agents[0].modes[0].velocity().linear();
    EXPECT_NEAR(std::hypot(v.x(), v.y()), 3.0, 1e-6);

    const auto markers = PredictionVisualizer::ToMarkerArray(snap, 3.0);
    // 1 body cylinder + 4 intent mode rays = 5 markers.
    EXPECT_EQ(markers.markers_size(), 5);
    EXPECT_EQ(markers.markers(0).header().frame_id(), "map");
}

TEST(PredictionServerTest, StationaryAgentWithYawGeneratesStartMode) {
    PredictionServer server(DefaultPredictionOptions());
    auto batch = MakeAgentsBatch(2.0, 11, 2.0, 1.0, 0.0, 0.0, 0.2f);
    batch.mutable_agents(0)->set_yaw(1.57079632679f);  // facing +y
    ASSERT_TRUE(server.UpdateAgents(batch));

    PredictionSnapshot snap;
    ASSERT_TRUE(server.Predict(2.1, 0.0, 0.0, snap));
    ASSERT_EQ(snap.agents.size(), 1u);
    const auto& pred = snap.agents[0];
    ASSERT_EQ(pred.modes.size(), 2u);
    EXPECT_NEAR(pred.weights[0], 0.8, 1e-6);
    EXPECT_NEAR(pred.weights[1], 0.2, 1e-6);
    EXPECT_NEAR(pred.modes[0].velocity().linear().y(), 0.0, 1e-6);
    EXPECT_NEAR(pred.modes[1].velocity().linear().y(), 0.4, 1e-4);
}

TEST(PredictionServerTest, MapAwareFilterSuppressesWallBoundMode) {
    PredictionServer server(DefaultPredictionOptions());
    // Agent at (1.0, 0.0) moving along +x at 1.0 m/s.
    // Wall along y < -0.15 blocks the Right mode (-20 deg -> y = -0.205 at 0.6s).
    ASSERT_TRUE(
        server.UpdateAgents(MakeAgentsBatch(3.0, 21, 1.0, 0.0, 1.0, 0.0, 0.1f)));
    FreeCheck wall = [](double /*x*/, double y, double radius) {
        return y - radius > -0.15;
    };
    PredictionSnapshot snap;
    ASSERT_TRUE(server.Predict(3.05, 0.0, 0.0, snap, wall));
    ASSERT_EQ(snap.agents.size(), 1u);
    const auto& w = snap.agents[0].weights;
    ASSERT_EQ(w.size(), 4u);
    // Mode 2 (Right) heads into the wall and must be strongly attenuated while
    // staying strictly positive for BeliefFilter.
    EXPECT_GT(w[2], 0.0);
    EXPECT_LT(w[2], 0.005);
    EXPECT_GT(w[1], 0.15);
    const double sum = std::accumulate(w.begin(), w.end(), 0.0);
    EXPECT_NEAR(sum, 1.0, 1e-9);
}

}  // namespace
}  // namespace prediction
}  // namespace autonomy
