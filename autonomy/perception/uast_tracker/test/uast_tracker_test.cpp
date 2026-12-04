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

#include "autonomy/perception/uast_tracker/uast_math.hpp"
#include "autonomy/perception/uast_tracker/uast_network.hpp"
#include "autonomy/perception/uast_tracker/uast_target_filter.hpp"
#include "autonomy/perception/uast_tracker/uast_target_branch.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <vector>

namespace {

namespace uast = autonomy::perception::uast;

struct Fixture {
    std::vector<float> depth;
    std::vector<float> mask;
    std::vector<float> obs;
    std::vector<float> endstate;
    std::vector<float> score;
    std::vector<float> body;
};

std::string FixturePath() {
    if (const char* path = std::getenv("UAST_FIXTURE_PATH")) {
        return path;
    }
    return "uast_tracker/testdata/uast_track_fixture.bin";
}

bool LoadFixture(const std::string& path, Fixture* fixture) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        return false;
    }
    char magic[8] = {};
    stream.read(magic, sizeof(magic));
    if (std::string(magic, sizeof(magic)) != "UASTFIX1") {
        return false;
    }
    int counts[6] = {};
    stream.read(reinterpret_cast<char*>(counts), sizeof(counts));
    if (counts[0] != 15360 || counts[1] != 960 || counts[2] != 135 ||
        counts[3] != 135 || counts[4] != 15 || counts[5] != 135) {
        return false;
    }
    std::vector<float>* arrays[6] = {
        &fixture->depth, &fixture->mask, &fixture->obs,
        &fixture->endstate, &fixture->score, &fixture->body};
    for (int i = 0; i < 6; ++i) {
        arrays[i]->resize(static_cast<size_t>(counts[i]));
        stream.read(reinterpret_cast<char*>(arrays[i]->data()),
                    counts[i] * sizeof(float));
        if (!stream) {
            return false;
        }
    }
    return true;
}

TEST(UastMath, LatticeMatchesConfig) {
    uast::LatticeParams params;
    const uast::Lattice lattice(params);
    ASSERT_EQ(lattice.traj_num(), 15);
    // 90 deg / 5 = 18 deg spacing, 60 deg / 3 = 20 deg spacing.
    EXPECT_NEAR(lattice.yaw(0), -36.0f * 3.14159265f / 180.0f, 1e-5f);
    EXPECT_NEAR(lattice.pitch(0), -20.0f * 3.14159265f / 180.0f, 1e-5f);
    EXPECT_NEAR(lattice.yaw(4), 36.0f * 3.14159265f / 180.0f, 1e-5f);
    EXPECT_NEAR(lattice.pitch(14), 20.0f * 3.14159265f / 180.0f, 1e-5f);
    EXPECT_NEAR(lattice.position(0).x(), 5.0f * std::cos(20.0f * 3.14159265f /
                                                        180.0f) *
                                            std::cos(36.0f * 3.14159265f /
                                                     180.0f),
                1e-4f);
}

TEST(UastMath, QuinticBoundaryConditions) {
    const uast::Poly5 poly(1.0f, 2.0f, 3.0f, 5.0f, -1.0f, 0.5f, 2.0f);
    EXPECT_NEAR(poly.Position(0.0f), 1.0f, 1e-5f);
    EXPECT_NEAR(poly.Position(2.0f), 5.0f, 1e-4f);
    EXPECT_NEAR(poly.Velocity(0.0f), 2.0f, 1e-5f);
    EXPECT_NEAR(poly.Velocity(2.0f), -1.0f, 1e-3f);
    EXPECT_NEAR(poly.Acceleration(0.0f), 3.0f, 1e-5f);
    EXPECT_NEAR(poly.Acceleration(2.0f), 0.5f, 1e-3f);
}

TEST(UastTargetBranch, TemplateMatchesSyntheticTarget) {
    cv::Mat rgb(96, 160, CV_8UC3, cv::Scalar(0, 0, 0));
    cv::Mat patch(20, 20, CV_8UC3);
    cv::randu(patch, cv::Scalar(0, 0, 0), cv::Scalar(255, 255, 255));
    patch.copyTo(rgb(cv::Rect(60, 30, 20, 20)));
    const std::string path = "/tmp/uast_template_test.png";
    ASSERT_TRUE(cv::imwrite(path, patch));
    uast::TemplateTargetBranch branch;
    std::string error;
    ASSERT_TRUE(branch.LoadTemplate(path, &error)) << error;
    uast::TargetDetection detection;
    ASSERT_TRUE(branch.Detect(rgb, 0.8f, &detection));
    EXPECT_GE(detection.score, 0.8f);
    EXPECT_NEAR(detection.bbox.x, 60, 2);
    EXPECT_NEAR(detection.bbox.y, 30, 2);
    std::remove(path.c_str());
}

TEST(UastTargetFilter, ConstantVelocityPrediction) {
    uast::TargetFilter filter;
    filter.Reset(Eigen::Vector3f::Zero());
    filter.Predict(1.0f);
    EXPECT_TRUE(filter.Update(Eigen::Vector3f(1.0f, 0.0f, 0.0f), 100.0f));
    filter.Predict(1.0f);
    EXPECT_NEAR(filter.position().x(), 2.0f, 0.35f);
    EXPECT_NEAR(filter.velocity().x(), 1.0f, 0.35f);
    // A 20 m jump is outside the 3-sigma gate and keeps the prediction.
    const Eigen::Vector3f before = filter.position();
    EXPECT_FALSE(filter.Update(Eigen::Vector3f(22.0f, 0.0f, 0.0f), 9.0f));
    EXPECT_LT((filter.position() - before).norm(), 1e-4f);
}

TEST(UastMath, PredToEndstateMatchesPythonFixture) {
    Fixture fixture;
    if (!LoadFixture(FixturePath(), &fixture)) {
        GTEST_SKIP() << "fixture not found: " << FixturePath();
    }
    const uast::Lattice lattice{uast::LatticeParams{}};
    for (int cell = 0; cell < 15; ++cell) {
        float prediction[9];
        for (int channel = 0; channel < 9; ++channel) {
            prediction[channel] =
                fixture.endstate[static_cast<size_t>(channel * 15 + cell)];
        }
        const auto body =
            uast::PredToEndstate(lattice, prediction, 14 - cell, 6.0f, 6.0f);
        for (int i = 0; i < 9; ++i) {
            EXPECT_NEAR(body[i],
                        fixture.body[static_cast<size_t>(cell * 9 + i)], 1e-4f)
                << "cell " << cell << " element " << i;
        }
    }
}

TEST(UastNetwork, OnnxMatchesTorchFixture) {
    const char* env = std::getenv("UAST_MODEL_PATH");
    const std::string model =
        env != nullptr ? env : "uast_tracker/models/uast_track.onnx";
    Fixture fixture;
    if (!LoadFixture(FixturePath(), &fixture)) {
        GTEST_SKIP() << "fixture not found: " << FixturePath();
    }
    std::ifstream probe(model);
    if (!probe) {
        GTEST_SKIP() << "model not found: " << model;
    }
    uast::UastNetwork network;
    std::string error;
    ASSERT_TRUE(network.Load(model, "onnx", &error)) << error;
    std::array<float, 135> endstate{};
    std::array<float, 15> score{};
    ASSERT_TRUE(network.Infer(fixture.depth, fixture.mask, fixture.obs,
                              &endstate, &score, &error))
        << error;
    for (int i = 0; i < 135; ++i) {
        EXPECT_NEAR(endstate[i], fixture.endstate[static_cast<size_t>(i)], 2e-4f)
            << "endstate " << i;
    }
    for (int i = 0; i < 15; ++i) {
        EXPECT_NEAR(score[i], fixture.score[static_cast<size_t>(i)], 2e-4f)
            << "score " << i;
    }
}

}  // namespace
