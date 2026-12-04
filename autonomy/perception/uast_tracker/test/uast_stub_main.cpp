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

// Component smoke test: construct UastTrackerComponent with its DAG config,
// feed synthetic depth/odometry frames directly through Proc(), and count the
// control/debug messages published by its 50 Hz control thread.

#include "autonomy/perception/uast_tracker/uast_tracker_component.hpp"
#include "autonomy/perception/uast_tracker/proto/uast_tracker_component_config.pb.h"

#include "autolink/autolink.hpp"
#include "autolink/time/time.hpp"

#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using Image = automsgs::msgs::sensor_msgs::Image;
using Odometry = automsgs::msgs::nav_msgs::Odometry;
using UastControl =
    autonomy::perception::uast::proto::UastControlCommand;
using UastTrajectory = autonomy::perception::uast::proto::UastTrajectory;

void FillOdometry(uint64_t ns, double x, double y, double z, Odometry* odom) {
    odom->mutable_header()->mutable_stamp()->set_sec(ns / 1000000000ULL);
    odom->mutable_header()->mutable_stamp()->set_nanosec(ns % 1000000000ULL);
    auto* pose = odom->mutable_pose()->mutable_pose()->mutable_pose();
    pose->mutable_position()->set_x(x);
    pose->mutable_position()->set_y(y);
    pose->mutable_position()->set_z(z);
    pose->mutable_orientation()->set_w(1.0);
    odom->mutable_twist()->mutable_twist()->mutable_linear()->set_x(0.0);
}

}  // namespace

int main(int argc, char** argv) {
    const bool template_mode =
        argc > 1 && std::string(argv[1]) == "--template";
    if (!autolink::Init(argv[0])) {
        return 1;
    }
    auto node = autolink::CreateNode("uast_component_smoke");
    if (!node) {
        return 1;
    }
    std::atomic<int> controls{0};
    std::atomic<int> trajectories{0};
    std::atomic<int> previews{0};
    std::atomic<int> visible_frames{0};
    auto control_reader = node->CreateReader<UastControl>(
        "/uast/control/position_command",
        [&controls](const std::shared_ptr<UastControl>&) { ++controls; });
    auto trajectory_reader = node->CreateReader<UastTrajectory>(
        "/uast/debug/trajectory",
        [&trajectories, &visible_frames](
            const std::shared_ptr<UastTrajectory>& trajectory) {
            ++trajectories;
            if (trajectory->target_visible()) {
                ++visible_frames;
            }
        });
    auto preview_reader = node->CreateReader<Image>(
        "/uast/debug/preview",
        [&previews](const std::shared_ptr<Image>&) { ++previews; });
    if (!control_reader || !trajectory_reader || !preview_reader) {
        return 1;
    }

    autolink::ComponentConfig config;
    config.set_name("uast_tracker_smoke");
    config.set_config_file_path(template_mode
                                     ? "conf/uast_tracker_template.pb.txt"
                                     : "conf/uast_tracker.pb.txt");
    config.add_readers()->set_channel("/camera/depth/image_rect_raw");
    config.add_readers()->set_channel("/odom");
    auto component =
        std::make_shared<autonomy::perception::uast::UastTrackerComponent>();
    if (!component->Initialize(config)) {
        std::fprintf(stderr, "component Initialize failed\n");
        return 1;
    }

    constexpr int kWidth = 160;
    constexpr int kHeight = 96;
    std::vector<float> depth(static_cast<size_t>(kWidth * kHeight));
    for (int r = 0; r < kHeight; ++r) {
        for (int c = 0; c < kWidth; ++c) {
            const float lateral =
                std::abs(static_cast<float>(c) - 0.5f * kWidth) /
                (0.5f * kWidth);
            depth[static_cast<size_t>(r * kWidth + c)] =
                2.0f + 10.0f * (1.0f - lateral);
        }
    }

    std::shared_ptr<autolink::Writer<Image>> rgb_writer;
    cv::Mat rgb_frame;
    if (template_mode) {
        cv::Mat target_template = cv::imread(
            "uast_tracker/models/target_template.png", cv::IMREAD_COLOR);
        if (target_template.empty()) {
            std::fprintf(stderr, "cannot read target template\n");
            return 1;
        }
        rgb_frame = cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(25, 25, 25));
        target_template.copyTo(rgb_frame(cv::Rect(84, 40, 20, 20)));
        for (int r = 40; r < 60; ++r) {
            for (int c = 84; c < 104; ++c) {
                depth[static_cast<size_t>(r * kWidth + c)] = 8.0f;
            }
        }
        rgb_writer = node->CreateWriter<Image>("/camera/color/image_raw");
        if (!rgb_writer) {
            return 1;
        }
        for (int i = 0; i < 50 && !rgb_writer->HasReader(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    int processed = 0;
    for (int frame = 0; frame < 60; ++frame) {
        const uint64_t ns = autolink::Time::Now().ToNanosecond();
        if (template_mode) {
            auto rgb = std::make_shared<Image>();
            rgb->mutable_header()->mutable_stamp()->set_sec(
                ns / 1000000000ULL);
            rgb->mutable_header()->mutable_stamp()->set_nanosec(
                ns % 1000000000ULL);
            rgb->mutable_header()->set_frame_id("camera_color_optical_frame");
            rgb->set_width(kWidth);
            rgb->set_height(kHeight);
            rgb->set_encoding("bgr8");
            rgb->set_step(kWidth * 3);
            rgb->set_data(rgb_frame.data, rgb_frame.total() * 3);
            rgb_writer->Write(*rgb);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        auto image = std::make_shared<Image>();
        image->mutable_header()->mutable_stamp()->set_sec(ns / 1000000000ULL);
        image->mutable_header()->mutable_stamp()->set_nanosec(
            ns % 1000000000ULL);
        image->mutable_header()->set_frame_id("camera_depth_optical_frame");
        image->set_width(kWidth);
        image->set_height(kHeight);
        image->set_encoding("32FC1");
        image->set_step(kWidth * sizeof(float));
        image->set_data(depth.data(), depth.size() * sizeof(float));

        auto odom = std::make_shared<Odometry>();
        FillOdometry(ns, 0.0, 0.0, 2.0, odom.get());
        if (component->Proc(image, odom)) {
            ++processed;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(400));
    std::printf(
        "smoke: processed=%d controls=%d trajectories=%d previews=%d "
        "visible=%d\n",
        processed, controls.load(), trajectories.load(), previews.load(),
        visible_frames.load());
    return processed > 50 ? 0 : 1;
}
