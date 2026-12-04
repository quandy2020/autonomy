#include "autonomy/perception/yolo_detector/tasks/depth/depth_task.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace autonomy::perception::base::depth {
namespace {

// Direct, scalar two-stage bilinear evaluation, matching the old decoder.
cv::Mat ReferenceResize(const cv::Mat& input, cv::Size size) {
    if (input.size() == size)
        return input.clone();
    cv::Mat output(size, CV_32FC1);
    const double xs = size.width > 1 ? (input.cols - 1.0) / (size.width - 1) : 0.0;
    const double ys = size.height > 1 ? (input.rows - 1.0) / (size.height - 1) : 0.0;
    for (int y = 0; y < size.height; ++y) {
        const double fy = y * ys;
        const int y0 = static_cast<int>(fy), y1 = std::min(y0 + 1, input.rows - 1);
        for (int x = 0; x < size.width; ++x) {
            const double fx = x * xs;
            const int x0 = static_cast<int>(fx), x1 = std::min(x0 + 1, input.cols - 1);
            const double top = std::lerp(input.at<float>(y0, x0), input.at<float>(y0, x1), fx - x0);
            const double bottom = std::lerp(input.at<float>(y1, x0), input.at<float>(y1, x1), fx - x0);
            output.at<float>(y, x) = static_cast<float>(std::lerp(top, bottom, fy - y0));
        }
    }
    return output;
}

void ExpectReference(const cv::Mat& input, cv::Size size) {
    const auto out = ResizeDepthAlignCorners(input, size);
    ASSERT_EQ(out.size(), size);
    ASSERT_EQ(out.type(), CV_32FC1);
    const auto expected = ReferenceResize(input, size);
    for (int y = 0; y < size.height; ++y) {
        for (int x = 0; x < size.width; ++x) {
            const float want = expected.at<float>(y, x), have = out.at<float>(y, x);
            // NaN payload is not part of the depth wire contract.
            EXPECT_TRUE(std::isnan(want) ? std::isnan(have) : std::memcmp(&want, &have, sizeof(float)) == 0)
                << "pixel (" << x << ", " << y << ')';
        }
    }
}

TEST(DepthResizeTest, MatchesPreviousInterpolationWithStridedInput) {
    cv::Mat backing(7, 12, CV_32FC1);
    cv::randu(backing, -5, 35);
    const cv::Mat input = backing(cv::Rect(2, 1, 7, 5));
    ASSERT_FALSE(input.isContinuous());
    for (const auto size : {cv::Size(21, 13), cv::Size(4, 17), cv::Size(12, 3),
                            cv::Size(1, 9), cv::Size(5, 1), input.size()}) {
        ExpectReference(input, size);
    }
    EXPECT_NE(ResizeDepthAlignCorners(input, input.size()).data, input.data);
}

TEST(DepthResizeTest, RetainsNonFiniteAndSingleRowBehaviour) {
    float pixels[] = {1.0F, 0.0F, std::numeric_limits<float>::infinity(),
                      std::numeric_limits<float>::quiet_NaN()};
    const cv::Mat input(1, 4, CV_32FC1, pixels);
    ExpectReference(input, {8, 11});
    ExpectReference(input, {2, 1});
    ExpectReference(input.t(), {6, 9});
}

}  // namespace
}  // namespace autonomy::perception::base::depth
