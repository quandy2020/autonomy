/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 */

/**
 * @file sand_planner_onnx_test.cpp
 * @brief Load toy and official SanD ONNX graphs through PolicyModel.
 */

#include "autonomy/common/network/common/tensor.hpp"
#include "autonomy/control/controller/policy_controller/config.hpp"
#include "autonomy/control/controller/policy_controller/model.hpp"
#include "autonomy/control/controller/policy_controller/runtime.hpp"

#include <google/protobuf/text_format.h>

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

#ifndef AUTONOMY_CONTROL_SOURCE_DIR
#define AUTONOMY_CONTROL_SOURCE_DIR "."
#endif

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {
namespace {

void Require(bool ok, const std::string& why) {
    if (!ok) throw std::runtime_error(why);
}

std::string TestdataFile(const std::string& name) {
    const char* env = std::getenv("AUTONOMY_SAND_PLANNER_ONNX_DIR");
    const std::string root = env != nullptr
                                 ? env
                                 : std::string(AUTONOMY_CONTROL_SOURCE_DIR) +
                                       "/testdata/sand_planner";
    return root + "/" + name;
}

bool FileExists(const std::string& path) {
    std::ifstream check(path);
    return static_cast<bool>(check);
}

std::shared_ptr<automsgs::msgs::sensor_msgs::Image> DepthFrame(int size,
                                                              float metres) {
    auto image = std::make_shared<automsgs::msgs::sensor_msgs::Image>();
    image->set_width(size);
    image->set_height(size);
    image->set_encoding("32FC1");
    image->set_step(static_cast<uint32_t>(size * 4));
    std::string payload(static_cast<std::size_t>(size * size * 4), 0);
    for (int i = 0; i < size * size; ++i) {
        std::memcpy(&payload[static_cast<std::size_t>(i) * 4], &metres, 4);
    }
    image->set_data(payload);
    return image;
}

void ToyPredictTwist() {
    const std::string onnx = TestdataFile("sand_planner_toy_denoiser_step.onnx");
    const std::string sidecar =
        TestdataFile("policy_config_sand_planner_toy.pb.txt");
    Require(FileExists(onnx), "missing " + onnx +
                                  " (run export_sand_planner_onnx.py --default-toy-onnx)");
    std::ifstream input(sidecar);
    Require(static_cast<bool>(input), "cannot read " + sidecar);
    std::ostringstream buffer;
    buffer << input.rdbuf();
    proto::PolicyConfig proto;
    Require(google::protobuf::TextFormat::ParseFromString(buffer.str(), &proto),
            "malformed toy sidecar");
    proto.mutable_engine()->set_model_path(onnx);
    PolicyConfig config;
    std::string error;
    Require(PolicyConfig::LoadFromProto(proto, &config, &error), error);
    auto model = PolicyModel::Create(config, &error);
    Require(model != nullptr, error);

    ObservationSnapshot snapshot;
    automsgs::msgs::geometry_msgs::PoseStamped pose;
    pose.mutable_pose()->mutable_orientation()->set_w(1.0);
    snapshot.pose = pose;
    auto path = std::make_shared<automsgs::msgs::nav_msgs::Path>();
    auto* goal = path->add_poses();
    goal->mutable_pose()->mutable_position()->set_x(2.0);
    snapshot.path = path;
    snapshot.depth_history.push_back(DepthFrame(8, 3.0f));

    ObservationEncodeContext encode;
    encode.sand_planner = config.effective_sand_planner();
    PolicyRuntimeBuffers buffers;
    automsgs::msgs::geometry_msgs::Twist twist;
    bool zero_filled = false;
    Require(PredictTwist(model, snapshot, encode, &buffers, &twist, &error,
                         &zero_filled),
            error);
    Require(!zero_filled, "toy graph zero-filled a required modality");
    Require(buffers.selected_sand_controls.size() == 8,
            "expected 8 SanD control points");
    Require(buffers.selected_sand_controls.front().norm() < 1e-5, "Q0 must be origin");
    Require(std::abs(buffers.selected_sand_controls.back().x() - 2.0) < 1e-3,
            "toy x0 should track the relative goal x");
    Require(std::abs(buffers.selected_sand_controls.back().y()) < 1e-3,
            "toy x0 should track the relative goal y");
}

void OfficialSingleForward() {
    const char* env = std::getenv("AUTONOMY_SAND_PLANNER_ONNX");
    const std::string onnx =
        env != nullptr
            ? env
            : std::string(AUTONOMY_CONTROL_SOURCE_DIR) +
                  "/conf/models/sand_planner_nomax_denoiser_step.onnx";
    if (!FileExists(onnx)) {
        std::cout << "skip official denoiser (missing " << onnx << ")\n";
        return;
    }
    proto::PolicyConfig proto;
    proto.set_name("sand_official");
    proto.set_mode(proto::INFERENCE_DIFFUSION);
    proto.mutable_observation()->set_depth(true);
    proto.mutable_observation()->set_goal(true);
    proto.mutable_observation()->set_previous_velocity(true);
    proto.mutable_action()->set_type(proto::ACTION_SPACE_SAND_PLANNER);
    proto.mutable_engine()->set_backend("onnx");
    proto.mutable_engine()->set_model_path(onnx);
    proto.mutable_diffusion()->set_horizon(8);
    proto.mutable_diffusion()->set_dim(3);
    proto.mutable_diffusion()->set_prediction_type(
        proto::DIFFUSION_PRED_VELOCITY);

    PolicyConfig config;
    std::string error;
    Require(PolicyConfig::LoadFromProto(proto, &config, &error), error);
    auto model = PolicyModel::Create(config, &error);
    Require(model != nullptr, error);

    ::autonomy::common::network::FloatTensorMap inputs;
    inputs["observation_depth"].assign(4 * 168 * 224, 1.5f);
    inputs["observation_goal"] = {4.0f, 0.0f, 0.0f};
    inputs["observation_previous_velocity"] = {0.0f, 0.0f, 0.0f};
    inputs["sample"].assign(24, 0.0f);
    inputs["timestep"] = {500.0f};
    ::autonomy::common::network::FloatTensorMap outputs;
    Require(model->RunInference(inputs, &outputs, &error), error);
    Require(outputs["action"].size() >= 24, "official action shorter than 24");
    for (std::size_t i = 0; i < 24; ++i) {
        Require(std::isfinite(outputs["action"][i]), "nonfinite official action");
    }
}

}  // namespace
}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy

int main() {
    try {
        autonomy::control::controller::policy_controller::ToyPredictTwist();
        autonomy::control::controller::policy_controller::OfficialSingleForward();
        std::cout << "sand planner onnx deployment checks passed\n";
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
