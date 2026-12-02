#include "autonomy/perception/tasks/room_segmentation/rrce_image.hpp"

#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace autonomy::perception::room_segmentation {
namespace {
constexpr int kMapSize = 512;
constexpr double kStride = 4;

void Check(const cv::Mat& bgr, double resolution, cv::Point2d origin, double yaw) {
    if (bgr.type() != CV_8UC3 || bgr.size() != cv::Size(kMapSize, kMapSize) ||
        !std::isfinite(resolution) || resolution <= 0 || !std::isfinite(origin.x) ||
        !std::isfinite(origin.y) || !std::isfinite(yaw))
        throw std::runtime_error("RRCE needs a standardized 512x512 raster and finite map geometry");
}
}  // namespace

void PrepareRrceImage(const cv::Mat& bgr, double metres_per_cell,
                      cv::Point2d origin, double yaw,
                      base::proto::ObjectInferenceRequest* request) {
    Check(bgr, metres_per_cell, origin, yaw);
    if (!request) throw std::runtime_error("Missing RRCE request");
    constexpr size_t pixels = kMapSize * kMapSize;
    std::vector<float> image(3 * pixels);
    for (int y = 0; y < kMapSize; ++y) {
        const auto* row = bgr.ptr<cv::Vec3b>(y);
        for (int x = 0; x < kMapSize; ++x) {
            for (size_t c = 0; c < 3; ++c) image[c * pixels + y * kMapSize + x] = row[x][c] / 255.f;
        }
    }
    auto* tensor = request->add_inputs();
    tensor->set_name("image");
    tensor->set_type(base::proto::OBJECT_TENSOR_FLOAT32);
    tensor->set_data(reinterpret_cast<const char*>(image.data()), image.size() * sizeof(float));
    auto* map = request->mutable_room_map();
    for (double step : {kStride, 0.0, 0.5, 0.0, -kStride, kMapSize - 0.5})
        map->add_model_to_grid(step);
    map->set_metres_per_cell(metres_per_cell);
    map->set_origin_x(origin.x);
    map->set_origin_y(origin.y);
    map->set_yaw_rad(yaw);
}

cv::Mat DrawRrceContours(const cv::Mat& bgr, double metres_per_cell,
                        cv::Point2d origin, double yaw,
                        const base::proto::ObjectInferenceResponse& response) {
    Check(bgr, metres_per_cell, origin, yaw);
    auto overlay = bgr.clone();
    auto fill = bgr.clone();
    const double c = std::cos(yaw), s = std::sin(yaw);
    const auto to_pixel = [&](const base::proto::RoomPoint& world) {
        const double x = world.x() - origin.x, y = world.y() - origin.y;
        return cv::Point(cvRound((c * x + s * y) / metres_per_cell - 0.5),
                         cvRound(kMapSize - 0.5 - (-s * x + c * y) / metres_per_cell));
    };
    const std::array<cv::Scalar, 6> colors{{{35, 120, 255}, {76, 219, 72}, {255, 170, 42},
                                            {160, 86, 255}, {200, 214, 41}, {140, 157, 230}}};
    for (int i = 0; i < response.rooms_size(); ++i) {
        const auto& room = response.rooms(i);
        std::vector<cv::Point> contour;
        for (const auto& point : room.contour()) contour.push_back(to_pixel(point));
        const auto color = colors[i % colors.size()];
        cv::fillPoly(fill, std::vector<std::vector<cv::Point>>{contour}, color);
        cv::polylines(overlay, contour, true, color, 2, cv::LINE_AA);
        cv::putText(overlay, std::to_string(i + 1), to_pixel(room.center()),
                    cv::FONT_HERSHEY_SIMPLEX, 0.45, {36, 36, 36}, 1, cv::LINE_AA);
    }
    cv::addWeighted(overlay, 0.65, fill, 0.35, 0, overlay);
    return overlay;
}
}  // namespace autonomy::perception::room_segmentation
