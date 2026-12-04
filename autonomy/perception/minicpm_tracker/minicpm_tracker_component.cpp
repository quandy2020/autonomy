/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_tracker_component.hpp"

#include "autonomy/common/logging.hpp"

#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <chrono>
#include <string>
#include <utility>
#include <vector>

namespace autonomy {
namespace perception {
namespace minicpm {
namespace {

uint64_t StampNs() { return autolink::Time::Now().ToNanosecond(); }

uint64_t MessageNs(const automsgs::msgs::std_msgs::Header& header) {
    return static_cast<uint64_t>(header.stamp().sec()) * 1000000000ULL +
           static_cast<uint64_t>(header.stamp().nanosec());
}

void SetVector(automsgs::msgs::geometry_msgs::Vector3* out,
               const std::array<float, 3>& p) {
    out->set_x(p[0]);
    out->set_y(p[1]);
    out->set_z(p[2]);
}

bool ToBgr(const automsgs::msgs::sensor_msgs::Image& msg, cv::Mat* out) {
    if (msg.encoding() != "bgr8" && msg.encoding() != "rgb8") return false;
    if (msg.width() == 0 || msg.height() == 0) return false;
    const uint32_t step = msg.step() == 0 ? msg.width() * 3 : msg.step();
    cv::Mat view(static_cast<int>(msg.height()), static_cast<int>(msg.width()),
                 CV_8UC3, const_cast<char*>(msg.data().data()), step);
    *out = view.clone();
    if (msg.encoding() == "rgb8") {
        cv::cvtColor(*out, *out, cv::COLOR_RGB2BGR);
    }
    return true;
}

}  // namespace

MiniCpmTrackerComponent::~MiniCpmTrackerComponent() { Clear(); }

bool MiniCpmTrackerComponent::Init() {
    if (!GetProtoConfig(&options_)) {
        AERROR << "MiniCPM tracker failed to load config";
        return false;
    }
    frame_id_ = options_.frame_id().empty() ? "camera" : options_.frame_id();
    if (!options_.policy_onnx().empty()) {
        MiniCpmNativeConfig config;
        config.dino_onnx = options_.dino_onnx();
        config.siglip_onnx = options_.siglip_onnx();
        config.policy_onnx = options_.policy_onnx();
        config.tokenizer_path = options_.tokenizer_path();
        config.instruction = options_.instruction();
        config.backend = options_.backend().empty() ? "onnx" : options_.backend();
        config.execution_provider = options_.execution_provider().empty()
                                       ? "cuda"
                                       : options_.execution_provider();
        config.max_vx = options_.max_vx();
        config.max_vy = options_.max_vy();
        config.max_wz = options_.max_wz();
        config.disable_lateral = options_.disable_lateral();
        config.direct_wp_idx = options_.direct_wp_idx() > 0
                                   ? options_.direct_wp_idx()
                                   : 1;
        config.control_dt = options_.control_rate_hz() > 1.0f
                                ? 1.0f / options_.control_rate_hz()
                                : 0.1f;
        native_ = std::make_unique<MiniCpmNativeTracker>();
        std::string error;
        if (!native_->Init(config, &error)) {
            AERROR << "MiniCPM native init failed: " << error;
            native_.reset();
            Clear();
            return false;
        }
        AINFO << "MiniCPM native tracker ready (DINOv3 + SigLIP + 0.5B policy)";
    } else {
        if (options_.server_url().empty()) {
            AERROR << "MiniCPM tracker needs server_url or policy_onnx";
            return false;
        }
        client_ = std::make_unique<MiniCpmHttpClient>(
            options_.server_url(), options_.instruction(),
            static_cast<int>(options_.upload_width()),
            static_cast<int>(options_.timeout_ms()));
    }

    control_writer_ = node_->CreateWriter<proto::MiniCpmControlCommand>(
        options_.control_topic());
    state_writer_ =
        node_->CreateWriter<proto::MiniCpmTrackerState>(options_.state_topic());
    preview_writer_ = node_->CreateWriter<Image>(options_.preview_topic());
    if (!control_writer_ || !state_writer_ || !preview_writer_) {
        AERROR << "MiniCPM tracker failed to create writers";
        Clear();
        return false;
    }
    running_.store(true);
    control_thread_ = std::thread(&MiniCpmTrackerComponent::ControlLoop, this);
    return true;
}

bool MiniCpmTrackerComponent::Proc(const std::shared_ptr<Image>& rgb) {
    if (rgb == nullptr || rgb->width() == 0 || rgb->height() == 0) return false;
    if (client_ == nullptr && native_ == nullptr) return false;

    const uint64_t now_ns = MessageNs(rgb->header());
    const double min_interval =
        1.0 / std::max(0.1f, options_.request_rate_hz());
    if (last_request_ns_ != 0 &&
        static_cast<double>(now_ns - last_request_ns_) * 1e-9 < min_interval) {
        return true;
    }
    last_request_ns_ = now_ns;

    cv::Mat image;
    if (!ToBgr(*rgb, &image)) {
        AERROR << "MiniCPM tracker expects bgr8 or rgb8";
        return false;
    }

    MiniCpmResult result;
    bool ok = false;
    if (native_) {
        MiniCpmNativeResult native_result;
        if (native_->Step(image, &native_result)) {
            result.ok = true;
            result.vx = native_result.vx;
            result.vy = native_result.vy;
            result.wz = native_result.wz;
            result.e2e_ms = native_result.vision_ms + native_result.policy_ms;
            result.vision_ms = native_result.vision_ms;
            result.policy_ms = native_result.policy_ms;
            result.native = true;
            for (int i = 0; i < kWaypoints; ++i) {
                result.waypoints.push_back(
                    {native_result.waypoints[i * 3],
                     native_result.waypoints[i * 3 + 1],
                     native_result.waypoints[i * 3 + 2]});
            }
            ok = true;
        } else {
            result.error = native_result.error;
        }
    } else {
        ok = client_->Predict(image, &result);
    }

    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        latest_ = result;
        latest_stamp_ns_ = now_ns;
    }
    if (!ok) {
        Publish(result, now_ns);
        return false;
    }
    ++frame_count_;

    if (preview_writer_->HasReader()) {
        cv::Mat preview = image;
        cv::rectangle(preview, cv::Rect(0, 0, preview.cols, 44),
                      cv::Scalar(0, 0, 0), -1);
        cv::putText(preview,
                    std::string("MiniCPM-RobotTrack") +
                        (result.native ? " native" : " http") +
                        "  vx=" + std::to_string(result.vx).substr(0, 5) +
                        "  wz=" + std::to_string(result.wz).substr(0, 5) +
                        "  e2e=" + std::to_string(result.e2e_ms).substr(0, 6) +
                        "ms",
                    cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                    cv::Scalar(0, 255, 0), 2);
        const int cx = preview.cols / 2;
        const int cy = preview.rows - 40;
        cv::line(preview, cv::Point(cx - 80, cy), cv::Point(cx + 80, cy),
                 cv::Scalar(80, 80, 80), 1);
        std::vector<cv::Point> pts;
        for (const auto& w : result.waypoints) {
            pts.emplace_back(cx + static_cast<int>(w[1] * 120.0f),
                             cy - static_cast<int>(w[0] * 120.0f));
        }
        if (pts.size() > 1) {
            cv::polylines(preview, pts, false, cv::Scalar(0, 220, 255), 2);
        }
        Image msg;
        msg.mutable_header()->mutable_stamp()->set_sec(now_ns / 1000000000ULL);
        msg.mutable_header()->mutable_stamp()->set_nanosec(now_ns % 1000000000ULL);
        msg.mutable_header()->set_frame_id(frame_id_);
        msg.set_height(preview.rows);
        msg.set_width(preview.cols);
        msg.set_encoding("bgr8");
        msg.set_step(preview.cols * 3);
        msg.set_data(preview.data, preview.total() * 3);
        preview_writer_->Write(msg);
    }
    Publish(result, now_ns);
    return true;
}

void MiniCpmTrackerComponent::ControlLoop() {
    const double period = options_.control_rate_hz() > 1.0f
                              ? 1.0 / options_.control_rate_hz()
                              : 0.1;
    auto wake = std::chrono::steady_clock::now();
    while (running_.load()) {
        wake += std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(period));
        std::this_thread::sleep_until(wake);
        if (!running_.load()) break;
        MiniCpmResult result;
        uint64_t stamp = 0;
        {
            std::lock_guard<std::mutex> lock(result_mutex_);
            result = latest_;
            stamp = latest_stamp_ns_;
        }
        const uint64_t now = StampNs();
        if (stamp == 0 || now - stamp > 1500000000ULL) {
            result.vx = 0.0f;
            result.vy = 0.0f;
            result.wz = 0.0f;
        }
        result.vx = std::clamp(result.vx, -options_.max_vx(),
                               options_.max_vx());
        result.wz = std::clamp(result.wz, -options_.max_wz(),
                               options_.max_wz());
        Publish(result, now);
    }
}

void MiniCpmTrackerComponent::Publish(const MiniCpmResult& result,
                                      uint64_t ns) {
    if (!control_writer_ || !control_writer_->HasReader()) return;
    proto::MiniCpmControlCommand command;
    command.mutable_header()->mutable_stamp()->set_sec(ns / 1000000000ULL);
    command.mutable_header()->mutable_stamp()->set_nanosec(ns % 1000000000ULL);
    command.mutable_header()->set_frame_id(frame_id_);
    command.set_vx(result.vx);
    command.set_vy(result.vy);
    command.set_wz(result.wz);
    command.set_e2e_ms(result.e2e_ms);
    command.set_server_ok(result.ok);
    for (const auto& p : result.waypoints) {
        SetVector(command.add_waypoints(), p);
    }
    control_writer_->Write(command);

    if (state_writer_ && state_writer_->HasReader()) {
        proto::MiniCpmTrackerState state;
        state.mutable_header()->CopyFrom(command.header());
        state.set_server_ok(result.ok);
        state.set_error(result.error);
        state.set_e2e_ms(result.e2e_ms);
        state.set_vision_ms(result.vision_ms);
        state.set_policy_ms(result.policy_ms);
        state.set_native(result.native);
        for (const auto& p : result.waypoints) {
            SetVector(state.add_waypoints(), p);
        }
        state_writer_->Write(state);
    }
}

void MiniCpmTrackerComponent::Clear() {
    running_.store(false);
    if (control_thread_.joinable()) control_thread_.join();
    control_writer_.reset();
    state_writer_.reset();
    preview_writer_.reset();
    client_.reset();
    native_.reset();
}

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy

AUTOLINK_REGISTER_COMPONENT(
    autonomy::perception::minicpm::MiniCpmTrackerComponent)
