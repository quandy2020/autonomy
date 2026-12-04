#include "autonomy/perception/minicpm_tracker/minicpm_tracker_http.hpp"

#include <gtest/gtest.h>

namespace {
namespace minicpm = autonomy::perception::minicpm;

TEST(MiniCpmHttp, ParsesVelocityAndWaypoints) {
    const std::string json = R"({
      "base_velocity": [0.12, -0.01, 0.08],
      "waypoints": [[0.5, 0.0, 0.0], [1.0, 0.1, 0.1]],
      "e2e_ms": 42.5
    })";
    minicpm::MiniCpmResult result;
    ASSERT_TRUE(minicpm::MiniCpmHttpClient::ParseResponse(json, &result));
    EXPECT_TRUE(result.ok);
    EXPECT_NEAR(result.vx, 0.12f, 1e-5f);
    EXPECT_NEAR(result.wz, 0.08f, 1e-5f);
    ASSERT_EQ(result.waypoints.size(), 2u);
    EXPECT_NEAR(result.waypoints[0][0], 0.5f, 1e-5f);
}

TEST(MiniCpmHttp, DerivesVelocityFromWaypoint) {
    const std::string json = R"({
      "trajectory": [[1.0, 0.2, 0.4]]
    })";
    minicpm::MiniCpmResult result;
    ASSERT_TRUE(minicpm::MiniCpmHttpClient::ParseResponse(json, &result));
    EXPECT_NEAR(result.vx, 0.4f, 1e-5f);
    EXPECT_NEAR(result.wz, 0.32f, 1e-5f);
}

TEST(MiniCpmHttp, SurfacesServerError) {
    minicpm::MiniCpmResult result;
    EXPECT_FALSE(minicpm::MiniCpmHttpClient::ParseResponse(
        R"({"error": "server not initialized"})", &result));
    EXPECT_EQ(result.error, "server not initialized");
}

}  // namespace
