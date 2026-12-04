/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

// Component smoke test: publish a KITTI scan as PointCloud2 and count the
// Detection3DArray / CenterPointFrame / preview messages.

#include "autonomy/perception/center_point_detector/center_point_detector_component.hpp"
#include "autonomy/perception/center_point_detector/proto/center_point_detector_component_config.pb.h"

#include "autolink/autolink.hpp"
#include "autolink/time/time.hpp"

#include <automsgs/msgs/sensor_msgs/point_cloud2.pb.h>
#include <automsgs/msgs/vision_msgs/detection3d_array.pb.h>
#include <opencv2/imgcodecs.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using PointCloud2 = automsgs::msgs::sensor_msgs::PointCloud2;

bool ReadBin(const std::string& path, std::vector<float>* points) {
    std::ifstream stream(path, std::ios::binary | std::ios::ate);
    if (!stream) {
        return false;
    }
    const std::streamsize size = stream.tellg();
    if (size <= 0 || size % 16 != 0) {
        return false;
    }
    stream.seekg(0);
    points->resize(static_cast<std::size_t>(size) / sizeof(float));
    stream.read(reinterpret_cast<char*>(points->data()), size);
    return stream.good();
}

}  // namespace

int main(int argc, char** argv) {
    if (!autolink::Init(argv[0])) {
        return 1;
    }
    const std::string scan = argc > 1 ? argv[1]
                                      : "center_point_detector/testdata/"
                                        "kitti_000000.bin";
    std::vector<float> points;
    if (!ReadBin(scan, &points)) {
        std::fprintf(stderr, "cannot read %s\n", scan.c_str());
        return 1;
    }
    auto node = autolink::CreateNode("center_point_smoke");
    std::atomic<int> detections{0};
    std::atomic<int> frames{0};
    std::atomic<int> previews{0};
    auto det_reader =
        node->CreateReader<automsgs::msgs::vision_msgs::Detection3DArray>(
            "/perception/center_point/detections",
            [&detections](const std::shared_ptr<
                          automsgs::msgs::vision_msgs::Detection3DArray>& msg) {
                if (msg) {
                    detections += static_cast<int>(msg->detections_size());
                }
            });
    std::atomic<double> last_pre{0.0};
    std::atomic<double> last_enc{0.0};
    std::atomic<double> last_head{0.0};
    std::atomic<double> last_post{0.0};
    std::atomic<int> last_voxels{0};
    std::atomic<int> last_boxes{0};
    auto frame_reader = node->CreateReader<
        autonomy::perception::centerpoint::proto::CenterPointFrame>(
        "/perception/center_point/frame",
        [&](const std::shared_ptr<
            autonomy::perception::centerpoint::proto::CenterPointFrame>& msg) {
            if (!msg) {
                return;
            }
            ++frames;
            last_pre.store(msg->preprocess_ms());
            last_enc.store(msg->encoder_ms());
            last_head.store(msg->head_ms());
            last_post.store(msg->postprocess_ms());
            last_voxels.store(msg->num_voxels());
            last_boxes.store(msg->boxes_size());
        });
    auto preview_reader =
        node->CreateReader<automsgs::msgs::sensor_msgs::Image>(
            "/perception/center_point/preview",
            [&previews](
                const std::shared_ptr<automsgs::msgs::sensor_msgs::Image>&
                    msg) {
                ++previews;
                if (msg && msg->width() > 0 && msg->height() > 0) {
                    cv::Mat view(msg->height(), msg->width(), CV_8UC3,
                                 const_cast<char*>(msg->data().data()),
                                 msg->step());
                    cv::imwrite("/tmp/center_point_component_preview.png",
                                view);
                }
            });
    if (!det_reader || !frame_reader || !preview_reader) {
        return 1;
    }

    auto writer = node->CreateWriter<PointCloud2>("/lidar/points");
    if (!writer) {
        return 1;
    }
    // --publish-only drives an external host (mainboard + DAG) instead of
    // instantiating the component in this process.
    const bool publish_only =
        argc > 2 && std::string(argv[2]) == "--publish-only";
    std::shared_ptr<
        autonomy::perception::centerpoint::CenterPointDetectorComponent>
        component;
    if (!publish_only) {
        autolink::ComponentConfig config;
        config.set_name("center_point_smoke");
        config.set_config_file_path("conf/center_point_detector.pb.txt");
        config.add_readers()->set_channel("/lidar/points");
        component = std::make_shared<
            autonomy::perception::centerpoint::CenterPointDetectorComponent>();
        if (!component->Initialize(config)) {
            std::fprintf(stderr, "component Initialize failed\n");
            return 1;
        }
    }

    const int num_points = static_cast<int>(points.size() / 4);
    if (publish_only) {
        // Give mainboard time to load the DAG before the first write.
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }
    const int frames_to_send = publish_only ? 5 : 3;
    for (int frame = 0; frame < frames_to_send; ++frame) {
        const uint64_t ns = autolink::Time::Now().ToNanosecond();
        PointCloud2 cloud;
        cloud.mutable_header()->mutable_stamp()->set_sec(ns / 1000000000ULL);
        cloud.mutable_header()->mutable_stamp()->set_nanosec(ns %
                                                             1000000000ULL);
        cloud.mutable_header()->set_frame_id("lidar");
        cloud.set_height(1);
        cloud.set_width(static_cast<uint32_t>(num_points));
        auto* fx = cloud.add_fields();
        fx->set_name("x");
        fx->set_offset(0);
        fx->set_datatype(automsgs::msgs::sensor_msgs::PointField::FLOAT32);
        fx->set_count(1);
        auto* fy = cloud.add_fields();
        fy->set_name("y");
        fy->set_offset(4);
        fy->set_datatype(automsgs::msgs::sensor_msgs::PointField::FLOAT32);
        fy->set_count(1);
        auto* fz = cloud.add_fields();
        fz->set_name("z");
        fz->set_offset(8);
        fz->set_datatype(automsgs::msgs::sensor_msgs::PointField::FLOAT32);
        fz->set_count(1);
        auto* fi = cloud.add_fields();
        fi->set_name("intensity");
        fi->set_offset(12);
        fi->set_datatype(automsgs::msgs::sensor_msgs::PointField::FLOAT32);
        fi->set_count(1);
        cloud.set_point_step(16);
        cloud.set_row_step(16 * static_cast<uint32_t>(num_points));
        cloud.set_is_dense(true);
        cloud.set_data(points.data(), points.size() * sizeof(float));
        writer->Write(cloud);
        std::this_thread::sleep_for(std::chrono::milliseconds(400));
    }
    std::this_thread::sleep_for(
        std::chrono::milliseconds(publish_only ? 1500 : 600));
    std::cout << (publish_only ? "dag-smoke: " : "smoke: ")
              << "points=" << num_points << " frames=" << frames.load()
              << " detections=" << detections.load()
              << " previews=" << previews.load()
              << " voxels=" << last_voxels.load()
              << " boxes=" << last_boxes.load() << " pre=" << last_pre.load()
              << "ms"
              << " enc=" << last_enc.load() << "ms"
              << " head=" << last_head.load() << "ms"
              << " post=" << last_post.load() << "ms" << std::endl;
    return frames.load() > 0 ? 0 : 1;
}
