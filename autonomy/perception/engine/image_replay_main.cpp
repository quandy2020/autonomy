#include <CLI/CLI.hpp>
#include <automsgs/msgs/sensor_msgs/image.pb.h>
#include <opencv2/imgcodecs.hpp>

#include "autolink/autolink.hpp"
#include "autolink/time/time.hpp"

#include <chrono>
#include <iostream>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace {

using Image = automsgs::msgs::sensor_msgs::Image;

struct Stream {
    std::shared_ptr<autolink::Writer<Image>> writer;
    Image image;
};

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Publish still images as live AutoLink camera frames"};
    std::vector<std::string> samples;
    int hz = 1;
    unsigned frames = 0;
    std::string frame_id = "camera_color_optical_frame";
    app.add_option("--sample", samples, "Repeatable /camera/topic=/path/to/image")->required();
    app.add_option("--hz", hz, "Replay rate")->check(CLI::Range(1, 30));
    app.add_option("--frames", frames, "Stop after this many frames (0: until Ctrl+C)");
    app.add_option("--frame-id", frame_id, "Camera optical frame");
    CLI11_PARSE(app, argc, argv);

    cv::setNumThreads(2);
    if (!autolink::Init(argv[0])) return 1;
    auto node = autolink::CreateNode("perception_image_replay");
    if (!node) return 1;
    std::set<std::string> topics;
    std::vector<Stream> streams;
    for (const auto& sample : samples) {
        const auto split = sample.find('=');
        const auto topic = sample.substr(0, split);
        if (split == std::string::npos || topic.empty() || topic.front() != '/' ||
            !topics.insert(topic).second) {
            std::cerr << "Invalid or duplicate --sample: " << sample << '\n';
            return 1;
        }
        const auto path = sample.substr(split + 1);
        auto pixels = cv::imread(path, cv::IMREAD_COLOR);
        auto writer = node->CreateWriter<Image>(topic);
        if (pixels.empty() || !writer) {
            std::cerr << "Cannot read " << path << " or create writer " << topic << '\n';
            return 1;
        }
        if (!pixels.isContinuous()) pixels = pixels.clone();
        auto& stream = streams.emplace_back();
        stream.writer = std::move(writer);
        auto& image = stream.image;
        image.mutable_header()->set_frame_id(frame_id);
        image.set_width(pixels.cols);
        image.set_height(pixels.rows);
        image.set_step(static_cast<uint32_t>(pixels.step));
        image.set_encoding("bgr8");
        image.set_data(reinterpret_cast<const char*>(pixels.data), pixels.total() * pixels.elemSize());
        std::cout << topic << " <- " << path << " (" << pixels.cols << 'x' << pixels.rows << ")\n";
    }
    const auto period = std::chrono::milliseconds(1000 / hz);
    for (unsigned i = 0; !autolink::IsShutdown() && (frames == 0 || i < frames); ++i) {
        const auto next = std::chrono::steady_clock::now() + period;
        const auto ns = autolink::Time::Now().ToNanosecond();
        for (auto& stream : streams) {
            auto* stamp = stream.image.mutable_header()->mutable_stamp();
            stamp->set_sec(ns / 1000000000ULL);
            stamp->set_nanosec(ns % 1000000000ULL);
            if (!stream.writer->Write(stream.image)) {
                std::cerr << "Failed to publish camera image\n";
                return 1;
            }
        }
        std::this_thread::sleep_until(next);
    }
    return 0;
}
