/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

// Component smoke test: publish one RGB + raw depth pair and count the
// refined depth / mask / preview / frame messages.

#include "autonomy/perception/depth_estimation/depth_estimator_component.hpp"
#include "autonomy/perception/depth_estimation/proto/depth_estimator_component_config.pb.h"

#include "autolink/autolink.hpp"
#include "autolink/time/time.hpp"

#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using Image = automsgs::msgs::sensor_msgs::Image;

void FillHeader(Image* message, const std::string& frame_id) {
    const uint64_t ns = autolink::Time::Now().ToNanosecond();
    message->mutable_header()->mutable_stamp()->set_sec(ns / 1000000000ULL);
    message->mutable_header()->mutable_stamp()->set_nanosec(ns % 1000000000ULL);
    message->mutable_header()->set_frame_id(frame_id);
}

}  // namespace

int main(int argc, char** argv) {
    if (!autolink::Init(argv[0])) {
        return 1;
    }
    const bool publish_only =
        argc > 2 && std::string(argv[2]) == "--publish-only";
    const std::string root = argc > 1 ? argv[1] : "depth_estimation/testdata";
    cv::Mat bgr = cv::imread(root + "/rgb.png", cv::IMREAD_COLOR);
    cv::Mat raw = cv::imread(root + "/raw_depth.png", cv::IMREAD_UNCHANGED);
    if (bgr.empty() || raw.empty()) {
        std::fprintf(stderr, "cannot read %s/rgb.png or raw_depth.png\n",
                     root.c_str());
        return 1;
    }

    auto node = autolink::CreateNode("depth_estimation_smoke");
    std::atomic<int> refined{0};
    std::atomic<int> masks{0};
    std::atomic<int> previews{0};
    std::atomic<int> frames{0};
    std::atomic<float> last_infer{0.0f};
    std::atomic<float> last_sparse{0.0f};
    std::atomic<float> last_refined{0.0f};

    auto refined_reader =
        node->CreateReader<Image>("/perception/depth_estimation/depth",
                                  [&](const std::shared_ptr<Image>& message) {
                                      if (message) {
                                          ++refined;
                                      }
                                  });
    auto mask_reader =
        node->CreateReader<Image>("/perception/depth_estimation/mask",
                                  [&](const std::shared_ptr<Image>& message) {
                                      if (message) {
                                          ++masks;
                                      }
                                  });
    auto preview_reader = node->CreateReader<Image>(
        "/perception/depth_estimation/preview",
        [&](const std::shared_ptr<Image>& message) {
            if (message && message->width() > 0 && message->height() > 0) {
                ++previews;
                cv::Mat view(message->height(), message->width(), CV_8UC3,
                             const_cast<char*>(message->data().data()),
                             message->step());
                cv::imwrite("/tmp/depth_estimation_preview.png", view);
            }
        });
    auto frame_reader = node->CreateReader<
        autonomy::perception::depthestimation::proto::DepthEstimationFrame>(
        "/perception/depth_estimation/frame",
        [&](const std::shared_ptr<
            autonomy::perception::depthestimation::proto::DepthEstimationFrame>&
                message) {
            if (!message) {
                return;
            }
            ++frames;
            last_infer.store(message->infer_ms());
            last_sparse.store(message->sparse_ratio());
            last_refined.store(message->refined_ratio());
        });
    if (!refined_reader || !mask_reader || !preview_reader || !frame_reader) {
        return 1;
    }

    std::shared_ptr<
        autonomy::perception::depthestimation::DepthEstimatorComponent>
        component;
    if (!publish_only) {
        autolink::ComponentConfig config;
        config.set_name("depth_estimation_smoke");
        config.set_config_file_path("conf/depth_estimator.pb.txt");
        config.add_readers()->set_channel("/perception/depth_estimation/rgb");
        config.add_readers()->set_channel(
            "/perception/depth_estimation/raw_depth");
        component = std::make_shared<
            autonomy::perception::depthestimation::DepthEstimatorComponent>();
        if (!component->Initialize(config)) {
            std::fprintf(stderr, "component Initialize failed\n");
            return 1;
        }
        // Let reader/writer discovery settle before the first publish.
        std::this_thread::sleep_for(std::chrono::milliseconds(800));
    }

    auto rgb_writer =
        node->CreateWriter<Image>("/perception/depth_estimation/rgb");
    auto depth_writer =
        node->CreateWriter<Image>("/perception/depth_estimation/raw_depth");
    if (!rgb_writer || !depth_writer) {
        return 1;
    }
    if (publish_only) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }
    const int frames_to_send = publish_only ? 3 : 2;
    for (int i = 0; i < frames_to_send; ++i) {
        Image rgb_message;
        FillHeader(&rgb_message, "camera");
        rgb_message.set_height(static_cast<uint32_t>(bgr.rows));
        rgb_message.set_width(static_cast<uint32_t>(bgr.cols));
        rgb_message.set_encoding("bgr8");
        rgb_message.set_step(static_cast<uint32_t>(bgr.cols * 3));
        rgb_message.set_data(bgr.data,
                             static_cast<std::size_t>(bgr.total()) * 3);

        cv::Mat raw16;
        if (raw.type() == CV_16U) {
            raw16 = raw;
        } else {
            cv::Mat as_float;
            raw.convertTo(as_float, CV_32F);
            as_float.convertTo(raw16, CV_16U, 1000.0);
        }
        Image depth_message;
        FillHeader(&depth_message, "camera");
        depth_message.set_height(static_cast<uint32_t>(raw16.rows));
        depth_message.set_width(static_cast<uint32_t>(raw16.cols));
        depth_message.set_encoding("16UC1");
        depth_message.set_step(static_cast<uint32_t>(raw16.cols * 2));
        depth_message.set_data(raw16.data,
                               static_cast<std::size_t>(raw16.total()) * 2);

        rgb_writer->Write(rgb_message);
        depth_writer->Write(depth_message);
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
    }
    std::this_thread::sleep_for(
        std::chrono::milliseconds(publish_only ? 1500 : 800));
    std::printf(
        "%srefined=%d masks=%d previews=%d frames=%d "
        "sparse=%.1f%% refined_ratio=%.1f%% infer=%.1fms\n",
        publish_only ? "dag-smoke: " : "smoke: ", refined.load(), masks.load(),
        previews.load(), frames.load(), last_sparse.load() * 100.0f,
        last_refined.load() * 100.0f, last_infer.load());
    const bool ok = publish_only ? frames.load() > 0 : refined.load() > 0;
    return ok ? 0 : 1;
}
