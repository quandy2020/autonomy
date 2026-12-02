#include <cstring>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>

#include "autonomy/perception/models/sam2/sam2_image.hpp"
#include "autonomy/perception/tasks/room_segmentation/rrce_image.hpp"

namespace autonomy::perception {
namespace {

const std::string& Input(const base::proto::ObjectInferenceRequest& request,
                         const std::string& name) {
    for (const auto& item : request.inputs())
        if (item.name() == name) return item.data();
    throw std::runtime_error("No input tensor " + name);
}

std::vector<float> ReadFloats(const std::string& bytes) {
    if (bytes.size() % sizeof(float)) throw std::runtime_error("Invalid byte count");
    std::vector<float> data(bytes.size() / sizeof(float));
    std::memcpy(data.data(), bytes.data(), bytes.size());
    return data;
}

TEST(ObjectImageAdaptersTest, Sam2ScalesBoxIntoEncoderCoordinates) {
    cv::Mat raster(100, 200, CV_8UC3, cv::Scalar(0, 128, 255));
    base::proto::ObjectInferenceRequest request;
    models::sam2::Prepare(raster, {}, {10, 20, 150, 90}, &request);
    EXPECT_EQ(request.inputs_size(), 5);
    EXPECT_EQ(ReadFloats(Input(request, "point_labels")), (std::vector<float>{2, 3}));
    const auto points = ReadFloats(Input(request, "point_coords"));
    EXPECT_NEAR(points.at(0), 51.2f, 1e-5f);
    EXPECT_NEAR(points.at(1), 204.8f, 1e-5f);
    EXPECT_FLOAT_EQ(points.at(2), 768.f);
    EXPECT_NEAR(points.at(3), 921.6f, 1e-4f);
    auto pixels = ReadFloats(Input(request, "image"));
    EXPECT_EQ(pixels.size(), 3 * 1024 * 1024);
    EXPECT_FLOAT_EQ(pixels.front(), (1.f - 0.485f) / 0.229f);  // first channel is red
    EXPECT_THROW(models::sam2::Prepare(raster, {200, 24}, {}, &request), std::runtime_error);
}

TEST(ObjectImageAdaptersTest, RrceRasterUsesBgrAndTopDownToMapTransform) {
    cv::Mat raster(512, 512, CV_8UC3, cv::Scalar(255, 128, 0));
    base::proto::ObjectInferenceRequest request;
    room_segmentation::PrepareRrceImage(raster, .05, {1.0, -2.0}, .55, &request);
    const auto& m = request.room_map();
    EXPECT_DOUBLE_EQ(m.metres_per_cell(), .05);
    EXPECT_DOUBLE_EQ(m.origin_x(), 1.0);
    EXPECT_DOUBLE_EQ(m.origin_y(), -2.0);
    EXPECT_DOUBLE_EQ(m.yaw_rad(), .55);
    EXPECT_EQ(std::vector<double>(m.model_to_grid().begin(), m.model_to_grid().end()),
              (std::vector<double>{4, 0, .5, 0, -4, 511.5}));
    const auto pixels = ReadFloats(Input(request, "image"));
    ASSERT_EQ(pixels.size(), 3 * 512 * 512);
    EXPECT_FLOAT_EQ(pixels[0], 1.f);
    EXPECT_FLOAT_EQ(pixels[512 * 512], 128.f / 255.f);
    EXPECT_FLOAT_EQ(pixels[2 * 512 * 512], 0.f);
    EXPECT_THROW(room_segmentation::PrepareRrceImage(raster, 0, {}, 0, &request), std::runtime_error);
}

}  // namespace
}  // namespace autonomy::perception
