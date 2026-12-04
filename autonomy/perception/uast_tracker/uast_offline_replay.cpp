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

// Offline closed-loop replay for the UAST policy: a synthetic corridor is
// ray-cast from the current pose, the C++ tracker produces a new primitive
// trajectory, and the vehicle follows the sampled quintic command. The final
// preview and occupancy PNGs are the visual artefacts of the integration test.

#include "autonomy/perception/uast_tracker/uast_tracker.hpp"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <CLI/CLI.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

using autonomy::perception::uast::OdometryState;
using autonomy::perception::uast::TrackerConfig;
using autonomy::perception::uast::UastTracker;

struct Box {
    Eigen::Vector3f min;
    Eigen::Vector3f max;
};

bool IntersectBox(const Eigen::Vector3f& origin, const Eigen::Vector3f& dir,
                  const Box& box, float* t_hit) {
    float tmin = 0.0f;
    float tmax = 1e9f;
    for (int axis = 0; axis < 3; ++axis) {
        const float d = dir[axis];
        const float o = origin[axis];
        if (std::abs(d) < 1e-6f) {
            if (o < box.min[axis] || o > box.max[axis]) return false;
            continue;
        }
        float t1 = (box.min[axis] - o) / d;
        float t2 = (box.max[axis] - o) / d;
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::max(tmin, t1);
        tmax = std::min(tmax, t2);
        if (tmin > tmax) return false;
    }
    *t_hit = tmin;
    return tmin > 0.0f;
}

std::vector<Box> BuildScene() {
    std::vector<Box> boxes;
    // Corridor walls and ceiling (ground is handled analytically).
    boxes.push_back({{-20.0f, 8.0f, 0.0f}, {80.0f, 9.0f, 8.0f}});
    boxes.push_back({{-20.0f, -9.0f, 0.0f}, {80.0f, -8.0f, 8.0f}});
    boxes.push_back({{-20.0f, -9.0f, 7.0f}, {80.0f, 9.0f, 8.0f}});
    boxes.push_back({{30.0f, -8.0f, 0.0f}, {31.0f, 8.0f, 8.0f}});
    boxes.push_back({{15.0f, -6.0f, 0.0f}, {16.0f, -3.0f, 6.0f}});
    boxes.push_back({{22.0f, 3.0f, 0.0f}, {23.0f, 6.0f, 6.0f}});
    boxes.push_back({{9.0f, 2.0f, 0.0f}, {9.8f, 5.0f, 5.0f}});
    return boxes;
}

void RenderDepth(const OdometryState& odom, const TrackerConfig& config,
                 const std::vector<Box>& scene, std::vector<float>* depth) {
    const int width = config.camera.width;
    const int height = config.camera.height;
    depth->assign(static_cast<size_t>(width * height), config.max_depth);
    const Eigen::Matrix3f rotation_wc =
        odom.orientation.toRotationMatrix() *
        Eigen::AngleAxisf(config.camera.pitch_deg / 180.0f * 3.14159265f,
                          Eigen::Vector3f::UnitY())
            .toRotationMatrix();
    for (int r = 0; r < height; ++r) {
        const float vc = static_cast<float>(height - 1 - r);
        for (int c = 0; c < width; ++c) {
            const float uc = static_cast<float>(width - 1 - c);
            const Eigen::Vector3f dir_camera(
                1.0f, (uc - config.camera.cx) / config.camera.fx,
                (vc - config.camera.cy) / config.camera.fy);
            const Eigen::Vector3f dir_world = rotation_wc * dir_camera;
            float best = config.max_depth;
            if (dir_world.z() < -1e-4f) {
                const float t = -odom.position.z() / dir_world.z();
                if (t > 0.0f) best = std::min(best, t);
            }
            for (const auto& box : scene) {
                float t = 0.0f;
                if (IntersectBox(odom.position, dir_world, box, &t)) {
                    best = std::min(best, t);
                }
            }
            (*depth)[static_cast<size_t>(r * width + c)] = best;
        }
    }
}

void SaveFilmstrip(const cv::Mat& preview, const std::string& path,
                   int index, int total) {
    cv::Mat frame = preview.clone();
    cv::putText(frame, "frame " + std::to_string(index) + "/" +
                           std::to_string(total),
                cv::Point(1000, 700), cv::FONT_HERSHEY_SIMPLEX, 0.6,
                cv::Scalar(255, 255, 255), 2);
    cv::imwrite(path, frame);
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"UAST C++ closed-loop replay"};
    std::string model;
    std::string out_dir = ".";
    std::string mode = "track";
    int frames = 90;
    app.add_option("--model", model, "uast_track.onnx")->required();
    app.add_option("--out", out_dir, "output directory");
    app.add_option("--mode", mode, "track or search");
    app.add_option("--frames", frames, "number of depth frames");
    CLI11_PARSE(app, argc, argv);

    TrackerConfig config;
    config.model_path = model;
    config.backend = "onnx";
    config.max_depth = 20.0f;
    config.initial_goal = Eigen::Vector3f(12.0f, -2.0f, 2.0f);
    if (mode == "search") {
        // Behind the y=8 wall: never visible, so the policy has to explore.
        config.initial_goal = Eigen::Vector3f(25.0f, 4.0f, 2.0f);
        config.search_radius = 10.0f;
        config.lost_timeout = 0.6f;
    }

    UastTracker tracker;
    std::string error;
    if (!tracker.Init(config, &error)) {
        std::fprintf(stderr, "tracker init failed: %s\n", error.c_str());
        return 1;
    }

    const std::vector<Box> scene = BuildScene();
    OdometryState odom;
    odom.position = Eigen::Vector3f(0.0f, 0.0f, 2.0f);
    odom.orientation = Eigen::Quaternionf::Identity();
    double now = 0.0;
    double total_inference_ms = 0.0;
    int inference_count = 0;
    int control_samples = 0;
    std::vector<float> depth;

    for (int frame = 0; frame < frames; ++frame) {
        RenderDepth(odom, config, scene, &depth);
        if (!tracker.Update(depth.data(), config.camera.width,
                            config.camera.height, odom, now, &error)) {
            std::fprintf(stderr, "update failed: %s\n", error.c_str());
            return 1;
        }
        total_inference_ms += tracker.stats().inference_ms;
        ++inference_count;

        // 50 Hz control between two 10 Hz depth frames.
        for (int k = 0; k < 10; ++k) {
            autonomy::perception::uast::ControlCommand command;
            if (tracker.Step(now, &command)) {
                ++control_samples;
                if (command.ready) {
                    odom.velocity = command.velocity;
                    odom.position += command.velocity * config.control_dt;
                    odom.orientation =
                        Eigen::Quaternionf(Eigen::AngleAxisf(
                            command.yaw, Eigen::Vector3f::UnitZ()));
                }
            }
            now += config.control_dt;
        }
        if (frame % 30 == 0) {
            SaveFilmstrip(tracker.preview(), out_dir + "/uast_frame_" +
                                                 std::to_string(frame) + ".png",
                          frame, frames);
        }
    }

    const cv::Mat& preview = tracker.preview();
    cv::imwrite(out_dir + "/uast_preview.png", preview);
    cv::imwrite(out_dir + "/uast_occupancy.png", tracker.occupancy_image());
    std::printf("mode=%s frames=%d control=%d avg_infer=%.2f ms "
                "visible=%d search=%d arrived=%d goal=(%.2f %.2f %.2f) "
                "pos=(%.2f %.2f %.2f)\n",
                mode.c_str(), frames, control_samples,
                inference_count > 0 ? total_inference_ms / inference_count : 0.0,
                tracker.stats().visible_pixels, tracker.stats().search_mode,
                tracker.stats().arrived, tracker.stats().target_world.x(),
                tracker.stats().target_world.y(),
                tracker.stats().target_world.z(), odom.position.x(),
                odom.position.y(), odom.position.z());
    return 0;
}
