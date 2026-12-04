#include "autonomy/perception/minicpm_tracker/minicpm_tracker_component.hpp"
#include "autonomy/perception/minicpm_tracker/proto/minicpm_tracker_component_config.pb.h"

#include "autolink/autolink.hpp"
#include "autolink/time/time.hpp"

#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <chrono>
#include <iostream>
#include <memory>
#include <thread>
#include <vector>

int main(int argc, char** argv) {
    const bool native_mode = argc > 1 && std::string(argv[1]) == "--native";
    if (!autolink::Init(argv[0])) return 1;
    auto node = autolink::CreateNode("minicpm_smoke");
    if (!node) return 1;
    std::atomic<int> controls{0};
    std::atomic<int> states{0};
    std::atomic<int> previews{0};
    auto control_reader = node->CreateReader<
        autonomy::perception::minicpm::proto::MiniCpmControlCommand>(
        "/minicpm/control/velocity",
        [&controls](const std::shared_ptr<autonomy::perception::minicpm::proto::MiniCpmControlCommand>&) { ++controls; });
    std::atomic<int> native_states{0};
    std::atomic<int> latency_samples{0};
    std::atomic<double> vision_total{0.0};
    std::atomic<double> policy_total{0.0};
    std::atomic<int> nonzero_wz{0};
    auto state_reader = node->CreateReader<
        autonomy::perception::minicpm::proto::MiniCpmTrackerState>(
        "/minicpm/debug/state",
        [&states, &native_states, &latency_samples, &vision_total, &policy_total](const std::shared_ptr<autonomy::perception::minicpm::proto::MiniCpmTrackerState>& msg) {
            ++states;
            if (msg && msg->native()) ++native_states;
            if (msg && msg->vision_ms() > 0.0f) {
                vision_total.store(vision_total.load() + msg->vision_ms());
                policy_total.store(policy_total.load() + msg->policy_ms());
                ++latency_samples;
            }
        });
    auto preview_reader = node->CreateReader<automsgs::msgs::sensor_msgs::Image>(
        "/minicpm/debug/preview",
        [&previews](const std::shared_ptr<automsgs::msgs::sensor_msgs::Image>& msg) {
            ++previews;
            if (msg && msg->width() > 0 && msg->height() > 0) {
                cv::Mat view(msg->height(), msg->width(), CV_8UC3,
                             const_cast<char*>(msg->data().data()), msg->step());
                cv::imwrite("/tmp/minicpm_preview.png", view);
            }
        });
    if (!control_reader || !state_reader || !preview_reader) return 1;

    autolink::ComponentConfig config;
    config.set_name("minicpm_smoke");
    config.set_config_file_path(native_mode
                                    ? "conf/minicpm_tracker_native.pb.txt"
                                    : "conf/minicpm_tracker.pb.txt");
    config.add_readers()->set_channel("/camera/color/image_raw");
    auto component = std::make_shared<
        autonomy::perception::minicpm::MiniCpmTrackerComponent>();
    if (!component->Initialize(config)) {
        std::cerr << "MiniCPM component Initialize failed" << std::endl;
        return 1;
    }

    cv::Mat scene(480, 640, CV_8UC3);
    for (int r = 0; r < scene.rows; ++r) {
        for (int c = 0; c < scene.cols; ++c) {
            scene.at<cv::Vec3b>(r, c) = cv::Vec3b(
                50 + c * 80 / scene.cols, 60 + r * 90 / scene.rows, 130);
        }
    }
    cv::rectangle(scene, cv::Rect(60, 250, 140, 180), cv::Scalar(40, 180, 90), -1);
    cv::rectangle(scene, cv::Rect(430, 230, 150, 200), cv::Scalar(180, 90, 40), -1);
    cv::circle(scene, cv::Point(320, 280), 46, cv::Scalar(30, 200, 230), -1);
    cv::putText(scene, "MOCK CAMERA - MiniCPM-RobotTrack", cv::Point(20, 35),
                cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(255, 255, 255), 2);

    std::vector<uint8_t> rgb(scene.data, scene.data + scene.total() * 3);
    int processed = 0;
    for (int frame = 0; frame < 20; ++frame) {
        const uint64_t ns = autolink::Time::Now().ToNanosecond();
        auto image = std::make_shared<automsgs::msgs::sensor_msgs::Image>();
        image->mutable_header()->mutable_stamp()->set_sec(ns / 1000000000ULL);
        image->mutable_header()->mutable_stamp()->set_nanosec(ns % 1000000000ULL);
        image->mutable_header()->set_frame_id("camera_color_optical_frame");
        image->set_width(640);
        image->set_height(480);
        image->set_encoding("bgr8");
        image->set_step(640 * 3);
        image->set_data(rgb.data(), rgb.size());
        if (component->Proc(image)) ++processed;
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    std::cout << "native=" << native_states.load() << " ";
    if (latency_samples.load() > 0) {
        std::cout << "vision_ms="
                  << vision_total.load() / latency_samples.load()
                  << " policy_ms="
                  << policy_total.load() / latency_samples.load()
                  << " ";
    }
    std::cout << "smoke: processed=" << processed
              << " controls=" << controls.load()
              << " states=" << states.load()
              << " previews=" << previews.load() << std::endl;
    return processed > 5 ? 0 : 1;
}
