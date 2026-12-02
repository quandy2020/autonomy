#include "autonomy/perception/tasks/semantic_seg/semantic_seg_task.hpp"

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include <limits>
#include <random>
#include <vector>

namespace autonomy::perception::base::semantic {
namespace {

cv::Mat Dense(const std::vector<float>& logits, int classes, cv::Size grid, cv::Size source) {
    cv::Mat labels(source, CV_8UC1, cv::Scalar(255));
    cv::Mat best(source, CV_32FC1, cv::Scalar(-std::numeric_limits<float>::infinity()));
    for (int i = 0; i < classes; ++i) {
        cv::Mat logits_i(grid, CV_32FC1, const_cast<float*>(logits.data() + i * grid.area()));
        cv::Mat resized, mask;
        cv::resize(logits_i, resized, source, 0, 0, cv::INTER_LINEAR);
        cv::compare(resized, best, mask, cv::CMP_GT);
        resized.copyTo(best, mask);
        labels.setTo(i, mask);
    }
    return labels;
}

TEST(SemanticResizeTest, MatchesDenseBilinearForRectangularOddResizes) {
    const cv::Size grid(7, 5);
    constexpr int classes = 17;
    std::vector<float> logits(classes * grid.area());
    std::mt19937 random(27091);
    std::uniform_real_distribution<float> distribution(-10, 10);
    for (auto& value : logits) value = distribution(random);
    for (const auto& source : {cv::Size(37, 31), cv::Size(7, 37), cv::Size(3, 4)}) {
        const auto actual = ResizeStretchLogits(logits.data(), classes, grid, source);
        EXPECT_EQ(cv::countNonZero(actual != Dense(logits, classes, grid, source)), 0);
    }
}

TEST(SemanticResizeTest, AnInteriorClassCanWinWithoutWinningAnyCorner) {
    const cv::Size grid(2, 2), source(9, 9);
    const std::vector<float> logits{4, 0, 0, 4, 0, 4, 4, 0, 3, 3, 3, 3, 3, 3, 3, 3};
    const auto actual = ResizeStretchLogits(logits.data(), 4, grid, source);
    EXPECT_EQ(actual.at<uint8_t>(4, 4), 2);  // first class wins ties
    EXPECT_EQ(cv::countNonZero(actual != Dense(logits, 4, grid, source)), 0);
}

TEST(SemanticResizeTest, LargeDecodeMatchesDenseAcrossRowBands) {
    // The production SegFormer dimensions exercise all parallel row bands.
    const cv::Size grid(128, 128), source(397, 513);
    constexpr int classes = 150;
    std::vector<float> logits(classes * grid.area());
    std::mt19937 random(4927);
    std::uniform_real_distribution<float> distribution(-4.0f, 4.0f);
    for (auto& value : logits) value = distribution(random);
    const auto actual = ResizeStretchLogits(logits.data(), classes, grid, source);
    EXPECT_EQ(cv::countNonZero(actual != Dense(logits, classes, grid, source)), 0);
}

TEST(SemanticResizeTest, NonFiniteValuesKeepDenseBehaviour) {
    const cv::Size grid(2, 2), source(11, 15);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const std::vector<float> logits{1, 1, nan, 1, 2, -2, 2, 3};
    const auto actual = ResizeStretchLogits(logits.data(), 2, grid, source);
    EXPECT_EQ(cv::countNonZero(actual != Dense(logits, 2, grid, source)), 0);
}

}  // namespace
}  // namespace autonomy::perception::base::semantic
