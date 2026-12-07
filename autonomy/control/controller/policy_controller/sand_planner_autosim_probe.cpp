/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

/**
 * @file sand_planner_autosim_probe.cpp
 * @brief Persistent encode→infer probe for AutoSim SanD closed-loop checks.
 *
 * One text header line plus a raw float32 depth raster per tick. The probe
 * keeps PolicyModel loaded and returns a differential-drive Twist along the
 * selected spline's Q1 (isolated AutoSim plant; native NMPC/MPPI is not
 * instantiated here).
 */

#include "autonomy/control/controller/policy_controller/config.hpp"
#include "autonomy/control/controller/policy_controller/model.hpp"
#include "autonomy/control/controller/policy_controller/runtime.hpp"

#include <google/protobuf/text_format.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace p = autonomy::control::controller::policy_controller;

namespace {

void Stamp(automsgs::msgs::std_msgs::Header* header, double seconds,
           const std::string& frame) {
    header->set_frame_id(frame);
    if (seconds < 0.0) {
        seconds = 0.0;
    }
    const auto sec = static_cast<int32_t>(seconds);
    header->mutable_stamp()->set_sec(sec);
    header->mutable_stamp()->set_nanosec(static_cast<uint32_t>(
        std::llround((seconds - static_cast<double>(sec)) * 1e9)));
}

void SetYaw(automsgs::msgs::geometry_msgs::Pose* pose, double yaw) {
    pose->mutable_orientation()->set_z(std::sin(yaw * 0.5));
    pose->mutable_orientation()->set_w(std::cos(yaw * 0.5));
}

bool FileExists(const std::string& path) {
    std::ifstream check(path);
    return static_cast<bool>(check);
}

std::string Flag(int argc, char** argv, const std::string& name,
                 const std::string& fallback = {}) {
    const std::string key = "--" + name;
    for (int i = 1; i + 1 < argc; ++i) {
        if (key == argv[i]) {
            return argv[i + 1];
        }
    }
    return fallback;
}

bool LoadSidecar(const std::string& sidecar, const std::string& onnx,
                 p::PolicyConfig* config, std::string* error) {
    std::ifstream input(sidecar);
    if (!input) {
        *error = "cannot read sidecar " + sidecar;
        return false;
    }
    std::ostringstream buffer;
    buffer << input.rdbuf();
    autonomy::control::proto::PolicyConfig proto;
    if (!google::protobuf::TextFormat::ParseFromString(buffer.str(), &proto)) {
        *error = "malformed sidecar " + sidecar;
        return false;
    }
    if (!onnx.empty()) {
        proto.mutable_engine()->set_model_path(onnx);
    }
    return p::PolicyConfig::LoadFromProto(proto, config, error);
}

bool ReadFully(int fd, char* dest, std::size_t bytes) {
    std::size_t off = 0;
    while (off < bytes) {
        const ssize_t n = ::read(fd, dest + off, bytes - off);
        if (n <= 0) {
            return false;
        }
        off += static_cast<std::size_t>(n);
    }
    return true;
}

bool ReadLineFd(int fd, std::string* line) {
    line->clear();
    char c = 0;
    while (ReadFully(fd, &c, 1)) {
        if (c == '\n') {
            return true;
        }
        line->push_back(c);
        if (line->size() > 4096) {
            return false;
        }
    }
    return false;
}

void TwistAlongQ1(const std::vector<Eigen::Vector3d>& controls,
                  double execute_speed, double max_wz, double* vx,
                  double* wz) {
    *vx = 0.0;
    *wz = 0.0;
    if (controls.size() < 2 || !std::isfinite(execute_speed) ||
        execute_speed <= 0.0) {
        return;
    }
    const Eigen::Vector3d& q1 = controls[1];
    const double heading = std::atan2(q1.y(), q1.x());
    const double range = std::hypot(q1.x(), q1.y());
    if (range < 1e-4) {
        return;
    }
    *vx = std::max(0.0, execute_speed * std::cos(heading));
    *wz = std::clamp(heading / 0.4, -max_wz, max_wz);
}

}  // namespace

int main(int argc, char** argv) {
    const std::string sidecar = Flag(argc, argv, "sidecar");
    const std::string onnx = Flag(argc, argv, "onnx");
    const int max_steps = std::max(
        0, std::atoi(Flag(argc, argv, "max-diffusion-steps", "0").c_str()));
    const double timeout_sec = std::max(
        0.1, std::atof(Flag(argc, argv, "timeout", "2").c_str()));
    if (sidecar.empty()) {
        std::cerr << "usage: sand_planner_autosim_probe --sidecar FILE "
                     "[--onnx FILE] [--max-diffusion-steps N]\n";
        return 2;
    }
    if (!FileExists(sidecar)) {
        std::cerr << "missing sidecar " << sidecar << '\n';
        return 2;
    }
    if (!onnx.empty() && !FileExists(onnx)) {
        std::cerr << "missing onnx " << onnx << '\n';
        return 2;
    }

    p::PolicyConfig config;
    std::string error;
    if (!LoadSidecar(sidecar, onnx, &config, &error)) {
        std::cerr << error << '\n';
        return 2;
    }
    auto model = p::PolicyModel::Create(config, &error);
    if (!model) {
        std::cerr << error << '\n';
        return 2;
    }

    p::ObservationEncodeContext encode;
    encode.sand_planner = config.effective_sand_planner();
    encode.max_diffusion_steps = max_steps;
    const double execute_speed =
        encode.sand_planner.execute_speed() > 0.0
            ? encode.sand_planner.execute_speed()
            : 0.5;
    const double max_wz = config.proto().action().limits().max_wz() > 0.0
                              ? config.proto().action().limits().max_wz()
                              : 1.0;
    const int history = std::max(1, encode.sand_planner.depth_history());

    p::PolicyRuntimeBuffers buffers;
    std::vector<std::shared_ptr<automsgs::msgs::sensor_msgs::Image>> depth_ring;

    {
        auto warm = std::make_shared<automsgs::msgs::sensor_msgs::Image>();
        Stamp(warm->mutable_header(), 1.0, "camera_link");
        warm->set_width(8);
        warm->set_height(8);
        warm->set_encoding("32FC1");
        warm->set_step(32);
        std::string payload(8 * 8 * 4, 0);
        const float metres = 3.0f;
        for (int i = 0; i < 64; ++i) {
            std::memcpy(&payload[static_cast<std::size_t>(i) * 4], &metres, 4);
        }
        warm->set_data(payload);
        p::ObservationSnapshot snapshot;
        automsgs::msgs::geometry_msgs::PoseStamped pose;
        Stamp(pose.mutable_header(), 1.0, "odom");
        pose.mutable_pose()->mutable_orientation()->set_w(1.0);
        snapshot.pose = pose;
        auto path = std::make_shared<automsgs::msgs::nav_msgs::Path>();
        Stamp(path->mutable_header(), 1.0, "odom");
        auto* goal = path->add_poses();
        Stamp(goal->mutable_header(), 1.0, "odom");
        goal->mutable_pose()->mutable_position()->set_x(1.0);
        snapshot.path = path;
        snapshot.image = warm;
        snapshot.depth_history.push_back(warm);
        snapshot.stamp_sec = 1.0;
        encode.now_sec = 1.0;
        automsgs::msgs::geometry_msgs::Twist twist;
        bool zero_filled = false;
        p::InferBudget budget;
        budget.max_diffusion_steps = max_steps;
        budget.timeout_sec = std::max(timeout_sec, 5.0);
        budget.start = std::chrono::steady_clock::now();
        const bool warm_ok = p::PredictTwist(
            model, snapshot, encode, &buffers, &twist, &error, &zero_filled,
            &budget);
        std::cerr << "SAND warmup " << (warm_ok ? "ok" : "err") << ' '
                  << error << '\n'
                  << std::flush;
        buffers = p::PolicyRuntimeBuffers{};
        error.clear();
    }

    const std::string status_path = Flag(argc, argv, "status");
    if (!status_path.empty()) {
        std::ofstream status(status_path, std::ios::trunc);
        status << "ready\n";
        status.flush();
    }
    std::cout << "SAND ready\n" << std::flush;
    std::cerr.flush();

    std::string header;
    while (ReadLineFd(STDIN_FILENO, &header)) {
        if (header.empty() || header == "quit") {
            break;
        }
        std::istringstream fields(header);
        int width = 0;
        int height = 0;
        double stamp = 0.0;
        double x = 0.0;
        double y = 0.0;
        double yaw = 0.0;
        double vx_in = 0.0;
        double wz_in = 0.0;
        double gx = 0.0;
        double gy = 0.0;
        if (!(fields >> width >> height >> stamp >> x >> y >> yaw >> vx_in >>
              wz_in >> gx >> gy) ||
            width <= 0 || height <= 0) {
            std::cout << "SAND err bad-header\n" << std::flush;
            continue;
        }
        const std::size_t pixels =
            static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
        std::string payload(pixels * 4, 0);
        if (!ReadFully(STDIN_FILENO, &payload[0], payload.size())) {
            std::cout << "SAND err short-depth\n" << std::flush;
            break;
        }

        auto image = std::make_shared<automsgs::msgs::sensor_msgs::Image>();
        Stamp(image->mutable_header(), stamp, "camera_link");
        image->set_width(static_cast<uint32_t>(width));
        image->set_height(static_cast<uint32_t>(height));
        image->set_encoding("32FC1");
        image->set_step(static_cast<uint32_t>(width * 4));
        image->set_data(payload);
        std::cout << "SAND got " << width << ' ' << height << ' '
                  << payload.size() << '\n'
                  << std::flush;
        depth_ring.push_back(image);
        while (static_cast<int>(depth_ring.size()) > history) {
            depth_ring.erase(depth_ring.begin());
        }

        p::ObservationSnapshot snapshot;
        automsgs::msgs::geometry_msgs::PoseStamped pose;
        Stamp(pose.mutable_header(), stamp, "odom");
        pose.mutable_pose()->mutable_position()->set_x(x);
        pose.mutable_pose()->mutable_position()->set_y(y);
        SetYaw(pose.mutable_pose(), yaw);
        snapshot.pose = pose;

        automsgs::msgs::geometry_msgs::TwistStamped velocity;
        Stamp(velocity.mutable_header(), stamp, "base_link");
        velocity.mutable_twist()->mutable_linear()->set_x(vx_in);
        velocity.mutable_twist()->mutable_angular()->set_z(wz_in);
        snapshot.velocity = velocity;

        auto path = std::make_shared<automsgs::msgs::nav_msgs::Path>();
        Stamp(path->mutable_header(), stamp, "odom");
        auto* goal = path->add_poses();
        Stamp(goal->mutable_header(), stamp, "odom");
        goal->mutable_pose()->mutable_position()->set_x(gx);
        goal->mutable_pose()->mutable_position()->set_y(gy);
        SetYaw(goal->mutable_pose(), yaw);
        snapshot.path = path;
        snapshot.image = image;
        for (const auto& frame : depth_ring) {
            snapshot.depth_history.push_back(frame);
        }
        snapshot.stamp_sec = stamp;
        encode.now_sec = stamp;

        automsgs::msgs::geometry_msgs::Twist twist;
        bool zero_filled = false;
        p::InferBudget budget;
        budget.max_diffusion_steps = max_steps;
        budget.timeout_sec = timeout_sec;
        budget.start = std::chrono::steady_clock::now();
        error.clear();
        const auto predict_start = std::chrono::steady_clock::now();
        if (!p::PredictTwist(model, snapshot, encode, &buffers, &twist, &error,
                             &zero_filled, &budget) ||
            zero_filled) {
            if (zero_filled && error.empty()) {
                error = "zero-filled required SanD observation";
            }
            const double predict_ms =
                std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - predict_start)
                    .count();
            std::cout << "SAND err " << error << ' ' << predict_ms << '\n'
                      << std::flush;
            continue;
        }

        double vx = twist.linear().x();
        double wz = twist.angular().z();
        if (config.is_sand_planner()) {
            TwistAlongQ1(buffers.selected_sand_controls, execute_speed, max_wz,
                         &vx, &wz);
        }
        encode.previous_plan_heading = Eigen::Vector3d(vx, 0.0, 0.0);
        encode.has_previous_plan_heading = true;

        const Eigen::Vector3d q1 =
            buffers.selected_sand_controls.size() > 1
                ? buffers.selected_sand_controls[1]
                : Eigen::Vector3d::Zero();
        const Eigen::Vector3d qn =
            buffers.selected_sand_controls.empty()
                ? Eigen::Vector3d::Zero()
                : buffers.selected_sand_controls.back();
        const double infer_ms = budget.infer_elapsed_ms > 0.0
                                    ? budget.infer_elapsed_ms
                                    : budget.ElapsedMs();
        std::cout << "SAND ok " << vx << ' ' << wz << ' ' << infer_ms << ' '
                  << buffers.selected_sand_controls.size() << ' ' << q1.x()
                  << ' ' << q1.y() << ' ' << qn.x() << ' ' << qn.y() << '\n'
                  << std::flush;
    }
    return 0;
}
