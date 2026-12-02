#include <chrono>
#include <cmath>
#include <thread>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <future>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include <CLI/CLI.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "autolink/autolink.hpp"
#include "autolink/time/time.hpp"
#include "autonomy/perception/proto/perception.pb.h"
#include "autonomy/perception/models/sam2/sam2_image.hpp"
#include "autonomy/perception/tasks/room_segmentation/rrce_image.hpp"

namespace {
namespace fs = std::filesystem;
namespace proto = autonomy::perception::base::proto;
namespace sam2 = autonomy::perception::models::sam2;
namespace room = autonomy::perception::room_segmentation;
constexpr uint64_t kMaxPayload = 64ULL * 1024 * 1024;

constexpr size_t ElementBytes(proto::ObjectTensorType type) {
    switch (type) {
        case proto::OBJECT_TENSOR_FLOAT32: return 4;
        case proto::OBJECT_TENSOR_INT32: return 4;
        case proto::OBJECT_TENSOR_INT64: return 8;
        case proto::OBJECT_TENSOR_UINT8: return 1;
        default: return 0;
    }
}

proto::ObjectTensorType ParseType(std::string_view type) {
    if (type == "f32") return proto::OBJECT_TENSOR_FLOAT32;
    if (type == "i32") return proto::OBJECT_TENSOR_INT32;
    if (type == "i64") return proto::OBJECT_TENSOR_INT64;
    if (type == "u8") return proto::OBJECT_TENSOR_UINT8;
    throw std::runtime_error("Unknown tensor type: " + std::string(type));
}

bool SimpleName(std::string_view name) {
    return !name.empty() && name.find_first_not_of(
        "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-") == std::string_view::npos;
}

void AddTensor(std::string_view arg, std::unordered_set<std::string>* names,
               uint64_t* bytes, proto::ObjectInferenceRequest* request) {
    const auto delim = arg.find(':');
    const auto assignment = arg.find('=');
    if (delim == arg.npos || assignment == arg.npos || assignment <= delim || assignment + 1 == arg.size())
        throw std::runtime_error("Expected tensor syntax TYPE:NAME=FILE");
    const auto type = ParseType(arg.substr(0, delim));
    const std::string name(arg.substr(delim + 1, assignment - delim - 1));
    if (!SimpleName(name) || !names->insert(name).second)
        throw std::runtime_error("Invalid or duplicate tensor name: " + name);
    const fs::path path(arg.substr(assignment + 1));
    if (!fs::is_regular_file(path)) throw std::runtime_error("Not a tensor file: " + path.string());
    const auto size = fs::file_size(path);
    if (size == 0 || size % ElementBytes(type) != 0 || size > kMaxPayload - *bytes)
        throw std::runtime_error("Invalid tensor file size: " + path.string());
    auto* input = request->add_inputs();
    input->set_name(name);
    input->set_type(type);
    auto& data = *input->mutable_data();
    data.resize(size);
    std::ifstream stream(path, std::ios::binary);
    if (!stream.read(data.data(), static_cast<std::streamsize>(size)))
        throw std::runtime_error("Could not read tensor file: " + path.string());
    *bytes += size;
}

void WriteBlob(const fs::path& path, const std::string& data) {
    if (fs::exists(path)) throw std::runtime_error("Refusing to overwrite: " + path.string());
    std::ofstream stream(path, std::ios::binary);
    if (!stream.write(data.data(), static_cast<std::streamsize>(data.size())))
        throw std::runtime_error("Could not write: " + path.string());
}
}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Send real binary tensors to the native AutoLink object inference service"};
    std::string service, frame = "camera_color_optical_frame", output, request_path, sam2_image, rrce_map;
    double resolution = 0, origin_x = 0, origin_y = 0, yaw = 0;
    std::vector<float> point, box;
    std::vector<std::string> tensors, expected;
    int timeout_ms = 20000;
    app.add_option("--service", service, "Absolute AutoLink service name")->required();
    app.add_option("--frame", frame, "Frame ID for tensor-file requests");
    app.add_option("--tensor", tensors, "Repeatable f32|i32|i64|u8:NAME=FILE");
    app.add_option("--request", request_path, "Complete binary ObjectInferenceRequest instead of --tensor");
    app.add_option("--sam2-image", sam2_image, "RGB image for SAM2.1 image prompting");
    app.add_option("--point", point, "SAM2 positive point x y")->expected(2);
    app.add_option("--box", box, "SAM2 box x1 y1 x2 y2")->expected(4);
    app.add_option("--rrce-map", rrce_map, "Standardized 512x512 RRCE map raster (requires --resolution)");
    app.add_option("--resolution", resolution, "RRCE metres per cell");
    app.add_option("--origin-x", origin_x, "RRCE map origin X in metres");
    app.add_option("--origin-y", origin_y, "RRCE map origin Y in metres");
    app.add_option("--yaw", yaw, "RRCE map orientation in radians");
    app.add_option("--output-dir", output, "Write the response and named output tensors to an existing directory");
    app.add_option("--expect", expected, "Require the named response tensor(s)");
    app.add_option("--timeout-ms", timeout_ms, "Request timeout")->check(CLI::Range(100, 120000));
    CLI11_PARSE(app, argc, argv);
    try {
        const int modes = !tensors.empty() + !request_path.empty() + !sam2_image.empty() + !rrce_map.empty();
        if (service.empty() || service.front() != '/' || modes != 1 ||
            (!output.empty() && !fs::is_directory(output)) ||
            (sam2_image.empty() && (!point.empty() || !box.empty())))
            throw std::runtime_error("Provide one of --request, --tensor --sam2-image or --rrce-map, with an existing output directory if requested");
        auto request = std::make_shared<proto::ObjectInferenceRequest>();
        cv::Mat image;
        if (!sam2_image.empty()) {
            image = cv::imread(sam2_image, cv::IMREAD_COLOR);
            sam2::Prepare(image, point, box, request.get());
            request->mutable_header()->set_frame_id(frame);
        } else if (!rrce_map.empty()) {
            image = cv::imread(rrce_map, cv::IMREAD_COLOR);
            room::PrepareRrceImage(image, resolution, {origin_x, origin_y}, yaw, request.get());
            request->mutable_header()->set_frame_id(frame);
        } else if (request_path.empty()) {
            std::unordered_set<std::string> seen;
            uint64_t bytes = 0;
            for (const auto& spec : tensors) AddTensor(spec, &seen, &bytes, request.get());
            request->mutable_header()->set_frame_id(frame);
        } else {
            if (!fs::is_regular_file(request_path) || fs::file_size(request_path) > kMaxPayload)
                throw std::runtime_error("Invalid binary request file");
            std::ifstream stream(request_path, std::ios::binary);
            if (!request->ParseFromIstream(&stream)) throw std::runtime_error("Cannot parse ObjectInferenceRequest");
        }
        if (!autolink::Init(argv[0])) throw std::runtime_error("AutoLink init failed");
        if (request_path.empty()) {
            const auto ns = autolink::Time::Now().ToNanosecond();
            auto* stamp = request->mutable_header()->mutable_stamp();
            stamp->set_sec(ns / 1000000000ULL);
            stamp->set_nanosec(ns % 1000000000ULL);
        }
        const auto node = autolink::CreateNode("perception_object_client");
        if (!node) throw std::runtime_error("Could not create AutoLink node");
        const auto client = node->CreateClient<proto::ObjectInferenceRequest, proto::ObjectInferenceResponse>(service);
        if (!client) throw std::runtime_error("Could not create AutoLink client");
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (!client->ServiceIsReady() && !autolink::IsShutdown() &&
               std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(25));
        if (!client->ServiceIsReady()) throw std::runtime_error("Service not available: " + service);
        const auto start = std::chrono::steady_clock::now();
        auto future = client->AsyncSendRequest(request);
        if (!future.valid() || future.wait_for(std::chrono::milliseconds(timeout_ms)) != std::future_status::ready)
            throw std::runtime_error("Request timed out: " + service);
        const auto response = future.get();
        const auto elapsed = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start);
        if (!response) throw std::runtime_error("No response from " + service);
        if (!response->error().empty()) throw std::runtime_error(response->error());
        std::unordered_set<std::string> names;
        for (const auto& tensor : response->outputs()) {
            const auto bytes = ElementBytes(tensor.type());
            if (!SimpleName(tensor.name()) || !names.insert(tensor.name()).second || bytes == 0 ||
                tensor.data().empty() || tensor.data().size() % bytes != 0)
                throw std::runtime_error("Malformed output tensor: " + tensor.name());
            std::cout << tensor.name() << ' ' << proto::ObjectTensorType_Name(tensor.type())
                      << " elements=" << tensor.data().size() / bytes << '\n';
        }
        for (const auto& name : expected)
            if (!names.count(name)) throw std::runtime_error("Missing expected tensor: " + name);
        if (!output.empty()) {
            WriteBlob(fs::path(output) / "response.pb", response->SerializeAsString());
            for (const auto& tensor : response->outputs())
                WriteBlob(fs::path(output) / (tensor.name() + ".bin"), tensor.data());
        }
        if (!sam2_image.empty()) {
            const auto prediction = sam2::Decode(*response, image.size());
            std::cout << "mask_pixels=" << cv::countNonZero(prediction.mask)
                      << " predicted_iou=" << prediction.score << '\n';
            if (!output.empty()) {
                cv::Mat tint = image.clone();
                tint.setTo(cv::Scalar(15, 220, 130), prediction.mask);
                cv::Mat overlay;
                cv::addWeighted(image, 0.55, tint, 0.45, 0, overlay);
                if (!point.empty())
                    cv::circle(overlay, cv::Point(cvRound(point[0]), cvRound(point[1])), 7,
                               cv::Scalar(30, 60, 255), -1, cv::LINE_AA);
                else
                    cv::rectangle(overlay, cv::Point(cvRound(box[0]), cvRound(box[1])),
                                  cv::Point(cvRound(box[2]), cvRound(box[3])), cv::Scalar(30, 60, 255), 2);
                const auto mask_path = fs::path(output) / "mask.png";
                const auto overlay_path = fs::path(output) / "overlay.png";
                if (fs::exists(mask_path) || fs::exists(overlay_path) ||
                    !cv::imwrite(mask_path.string(), prediction.mask) || !cv::imwrite(overlay_path.string(), overlay))
                    throw std::runtime_error("Could not write new SAM2 mask/overlay files");
            }
        }
        if (!rrce_map.empty()) {
            for (const auto& r : response->rooms()) {
                std::cout << "room contour=" << r.contour_size() << " center_m=(" << r.center().x()
                          << ',' << r.center().y() << ") size_m=" << r.width_m() << 'x' << r.height_m() << '\n';
            }
            if (!output.empty()) {
                const auto path = fs::path(output) / "rooms.png";
                if (fs::exists(path) || !cv::imwrite(path.string(),
                    room::DrawRrceContours(image, resolution, {origin_x, origin_y}, yaw, *response)))
                    throw std::runtime_error("Could not write new RRCE overlay image");
            }
        }
        for (const auto& detection : response->detections_3d().detections()) {
            const auto& p = detection.bbox().center().position();
            const auto& d = detection.bbox().size();
            if (detection.results_size() == 0) continue;
            const auto& h = detection.results(0).hypothesis();
            std::cout << "box3d " << h.class_id() << " score=" << h.score() << " center_m=("
                      << p.x() << ',' << p.y() << ',' << p.z() << ") size_m=" << d.x() << 'x' << d.y() << 'x' << d.z() << '\n';
        }
        std::cout << "roundtrip_ms=" << elapsed.count() << " rooms=" << response->rooms_size()
                  << " detections_3d=" << response->detections_3d().detections_size() << '\n';
        return 0;
    } catch (const std::exception& e) {
        std::cerr << e.what() << '\n';
        return 1;
    }
}
