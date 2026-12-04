#include "autonomy/perception/yolo_detector/engine/task_preview.hpp"

#include <gtest/gtest.h>

namespace autonomy::perception::base {
namespace {

using automsgs::msgs::sensor_msgs::Image;

Image Source() {
    Image image;
    image.set_width(80);
    image.set_height(64);
    image.set_step(240);
    image.set_encoding("rgb8");
    image.mutable_header()->set_frame_id("test_camera");
    image.mutable_header()->mutable_stamp()->set_nanosec(12);
    image.set_data(std::string(80 * 64 * 3, '\0'));
    return image;
}

TEST(TaskPreviewTest, ColorizesSourceAlignedSemanticLabels) {
    const auto source = Source();
    Outputs outputs;
    outputs.semantic.set_width(source.width());
    outputs.semantic.set_height(source.height());
    outputs.semantic.set_step(source.width());
    outputs.semantic.set_encoding("mono8");
    outputs.semantic.set_data(std::string(80 * 64, '\2'));
    Image preview;
    ASSERT_TRUE(RenderTaskPreview(proto::TASK_SEMANTIC, source, outputs, &preview));
    EXPECT_EQ(preview.encoding(), "bgr8");
    EXPECT_EQ(preview.width(), source.width());
    EXPECT_EQ(preview.height(), source.height());
    EXPECT_EQ(preview.step(), source.step());
    EXPECT_EQ(preview.header().SerializeAsString(), source.header().SerializeAsString());
    EXPECT_NE(preview.data(), source.data());
    EXPECT_EQ(outputs.semantic.data(), std::string(80 * 64, '\2'));
}

TEST(TaskPreviewTest, DrawsInstanceMaskWithoutRequiringABox) {
    const auto source = Source();
    Outputs outputs;
    auto* mask = outputs.instance_masks.add_masks();
    mask->set_width(80);
    mask->set_height(64);
    mask->set_step(80);
    mask->set_encoding("mono8");
    mask->set_data(std::string(80 * 32, '\0') + std::string(80 * 32, '\377'));
    Image preview;
    ASSERT_TRUE(RenderTaskPreview(proto::TASK_SEGMENT, source, outputs, &preview));
    EXPECT_EQ(preview.data().substr(0, 80 * 32 * 3), std::string(80 * 32 * 3, '\0'));
    EXPECT_NE(preview.data().substr(80 * 32 * 3), std::string(80 * 32 * 3, '\0'));
}

TEST(TaskPreviewTest, RejectsMissingOrCorruptRaster) {
    auto source = Source();
    Outputs outputs;
    Image preview;
    EXPECT_FALSE(RenderTaskPreview(proto::TASK_DEPTH, source, outputs, &preview));
    source.clear_data();
    EXPECT_FALSE(RenderTaskPreview(proto::TASK_DETECT, source, outputs, &preview));
}

}  // namespace
}  // namespace autonomy::perception::base
