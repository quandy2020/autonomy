#include "autonomy/perception/yolo_detector/engine/task_preview.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <opencv2/imgproc.hpp>
#include <string>
#include <vector>

namespace autonomy::perception::base {
namespace {

using automsgs::msgs::sensor_msgs::Image;
using automsgs::msgs::vision_msgs::Detection2DArray;

cv::Mat ImageView(const Image& message, int type, size_t bytes_per_pixel) {
    if (message.width() == 0 || message.height() == 0 ||
        message.width() > std::numeric_limits<int>::max() ||
        message.height() > std::numeric_limits<int>::max() ||
        message.step() < bytes_per_pixel * message.width() ||
        message.data().size() < static_cast<uint64_t>(message.step()) * message.height())
        return {};
    return {static_cast<int>(message.height()), static_cast<int>(message.width()),
            type, const_cast<char*>(message.data().data()), message.step()};
}

const cv::Vec3b& Palette(uint8_t id) {
    static const cv::Mat palette = [] {
        cv::Mat hsv(1, 256, CV_8UC3);
        for (int i = 0; i < hsv.cols; ++i)
            hsv.at<cv::Vec3b>(0, i) = {static_cast<uint8_t>(i * 67 % 180), 210, 245};
        cv::Mat bgr;
        cv::cvtColor(hsv, bgr, cv::COLOR_HSV2BGR);
        return bgr;
    }();
    return palette.at<cv::Vec3b>(0, id);
}

cv::Scalar Color(int index) {
    const auto& color = Palette(static_cast<uint8_t>(index));
    return cv::Scalar(color[0], color[1], color[2]);
}

void Label(cv::Mat& frame, const std::string& text, cv::Point point, double scale) {
    int baseline = 0;
    const auto size = cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &baseline);
    const int x = std::clamp(point.x, 0, std::max(0, frame.cols - size.width - 8));
    const int y = std::clamp(point.y, std::min(frame.rows - 1, size.height + 4), frame.rows - 1);
    cv::rectangle(frame, {x, y - size.height - 4}, {x + size.width + 8, y + baseline},
                  {24, 29, 34}, cv::FILLED);
    cv::putText(frame, text, {x + 4, y}, cv::FONT_HERSHEY_SIMPLEX, scale,
                {245, 245, 245}, 1, cv::LINE_AA);
}

std::string Score(double score) {
    return " " + std::to_string(static_cast<int>(std::lround(score * 100))) + "%";
}

void DrawBoxes(cv::Mat& frame, const Detection2DArray& results, double scale,
               int max_labels = std::numeric_limits<int>::max()) {
    for (int i = 0; i < results.detections_size(); ++i) {
        const auto& result = results.detections(i);
        if (!result.has_bbox()) continue;
        const auto& box = result.bbox();
        const auto& center = box.center().position();
        const double c = std::cos(box.center().theta());
        const double s = std::sin(box.center().theta());
        std::vector<cv::Point> ring;
        for (const auto& sign : {cv::Point(-1, -1), cv::Point(1, -1),
                                 cv::Point(1, 1), cv::Point(-1, 1)}) {
            const double x = sign.x * box.size_x() * 0.5;
            const double y = sign.y * box.size_y() * 0.5;
            ring.emplace_back(cv::saturate_cast<int>(center.x() + c * x - s * y),
                              cv::saturate_cast<int>(center.y() + s * x + c * y));
        }
        cv::polylines(frame, ring, true, Color(i), std::max(2, static_cast<int>(scale * 3)),
                      cv::LINE_AA);
        if (i < max_labels && result.results_size()) {
            const auto& h = result.results(0).hypothesis();
            const auto tag = result.id().empty() ? "" : " #" + result.id();
            Label(frame, h.class_id() + tag + Score(h.score()), ring.front(), scale);
        }
    }
}

cv::Point BottomLabel(const cv::Mat& frame, double scale) {
    return {8, frame.rows - cvRound(14 * scale)};
}

void DrawSkeletons(cv::Mat& frame, const proto::KeypointFrame& poses) {
    // COCO order. Other pose exports still show their individual landmarks.
    static constexpr std::array<std::array<int, 2>, 18> kEdges{{
        {0, 1}, {0, 2}, {1, 3}, {2, 4}, {5, 6}, {5, 7}, {7, 9}, {6, 8},
        {8, 10}, {5, 11}, {6, 12}, {11, 12}, {11, 13}, {13, 15}, {12, 14},
        {14, 16}, {3, 5}, {4, 6}}};
    const auto xy = [](const proto::Keypoint& p) {
        return cv::Point(cvRound(p.x()), cvRound(p.y()));
    };
    for (const auto& pose : poses.people()) {
        if (pose.points_size() == 17) {
            for (size_t i = 0; i < kEdges.size(); ++i) {
                const auto& a = pose.points(kEdges[i][0]);
                const auto& b = pose.points(kEdges[i][1]);
                if (a.score() >= 0.5F && b.score() >= 0.5F)
                    cv::line(frame, xy(a), xy(b), Color(i), 3, cv::LINE_AA);
            }
        }
        for (const auto& point : pose.points())
            if (point.score() >= 0.5F)
                cv::circle(frame, xy(point), std::max(3, frame.cols / 190),
                           {70, 245, 250}, cv::FILLED, cv::LINE_AA);
    }
}

bool DrawSemantic(cv::Mat& frame, const Image& semantic, double scale) {
    auto labels = ImageView(semantic, CV_8UC1, 1);
    if (semantic.encoding() != "mono8" || labels.size() != frame.size()) return false;
    std::array<size_t, 255> pixels{};
    for (int y = 0; y < frame.rows; ++y) {
        auto* canvas = frame.ptr<cv::Vec3b>(y);
        const auto* ids = labels.ptr<uint8_t>(y);
        for (int x = 0; x < frame.cols; ++x) {
            if (ids[x] == 255) continue;
            ++pixels[ids[x]];
            const auto& color = Palette(ids[x]);
            for (int c = 0; c < 3; ++c)
                canvas[x][c] = (canvas[x][c] + color[c]) / 2;
        }
    }
    const auto classes = std::count_if(pixels.begin(), pixels.end(), [](size_t n) { return n != 0; });
    if (classes == 0) return false;
    Label(frame, std::to_string(classes) + " semantic classes", BottomLabel(frame, scale), scale);
    return true;
}

bool DrawDepth(cv::Mat& frame, const Image& depth, double scale) {
    auto image = ImageView(depth, CV_32FC1, sizeof(float));
    if (depth.encoding() != "32FC1" || depth.is_bigendian() || image.size() != frame.size())
        return false;
    std::vector<float> sample;
    for (int y = 0; y < image.rows; y += 8)
        for (int x = 0; x < image.cols; x += 8) {
            const float d = image.at<float>(y, x);
            if (std::isfinite(d) && d > 0) sample.push_back(d);
        }
    if (sample.empty()) return false;
    std::sort(sample.begin(), sample.end());
    const float near = sample[sample.size() * 5 / 100];
    const float far = sample[sample.size() * 95 / 100];
    cv::Mat value(image.size(), CV_8UC1, cv::Scalar(0));
    cv::Mat valid(image.size(), CV_8UC1, cv::Scalar(0));
    for (int y = 0; y < image.rows; ++y) {
        const auto* row = image.ptr<float>(y);
        for (int x = 0; x < image.cols; ++x) {
            const float d = row[x];
            if (!std::isfinite(d) || d <= 0) continue;
            value.at<uint8_t>(y, x) = 255 - cv::saturate_cast<uint8_t>(
                (d - near) * 255 / std::max(far - near, 1e-4F));
            valid.at<uint8_t>(y, x) = 255;
        }
    }
    cv::Mat colored;
    cv::applyColorMap(value, colored, cv::COLORMAP_TURBO);
    cv::addWeighted(frame, 0.25, colored, 0.75, 0, colored);
    colored.copyTo(frame, valid);
    Label(frame, cv::format("Predicted depth %.1f-%.1f m (p5-p95)", near, far),
          BottomLabel(frame, scale), scale);
    return true;
}

}  // namespace

bool RenderTaskPreview(proto::TaskKind kind, const Image& source,
                       const Outputs& outputs, Image* preview) {
    if (!preview || (source.encoding() != "bgr8" && source.encoding() != "rgb8")) return false;
    auto image = ImageView(source, CV_8UC3, 3);
    if (image.empty()) return false;
    cv::Mat frame;
    if (source.encoding() == "rgb8")
        cv::cvtColor(image, frame, cv::COLOR_RGB2BGR);
    else
        frame = image.clone();
    const double scale = std::clamp(frame.cols / 1100.0, 0.54, 1.5);
    switch (kind) {
        case proto::TASK_DETECT: DrawBoxes(frame, outputs.detections, scale); break;
        case proto::TASK_OBB: {
            const int count = outputs.obb.detections_size();
            // Dense aerial scenes remain readable if only the first few boxes
            // have text; every predicted rotated polygon is still drawn.
            DrawBoxes(frame, outputs.obb, scale, count > 16 ? 6 : count);
            if (count > 16)
                Label(frame, std::to_string(count) + " rotated boxes", BottomLabel(frame, scale), scale);
            break;
        }
        case proto::TASK_TRACK: DrawBoxes(frame, outputs.tracks, scale); break;
        case proto::TASK_POSE:
            DrawBoxes(frame, outputs.poses, scale);
            DrawSkeletons(frame, outputs.keypoints);
            break;
        case proto::TASK_SEGMENT: {
            cv::Mat tinted = frame.clone();
            for (int i = 0; i < outputs.instance_masks.masks_size(); ++i) {
                const auto& mask = outputs.instance_masks.masks(i);
                auto view = ImageView(mask, CV_8UC1, 1);
                if (mask.encoding() == "mono8" && view.size() == frame.size())
                    tinted.setTo(Color(i), view);
            }
            cv::addWeighted(frame, 0.54, tinted, 0.46, 0, frame);
            DrawBoxes(frame, outputs.masks, scale);
            break;
        }
        case proto::TASK_CLASSIFY: {
            const int n = std::min(outputs.classification.results_size(), 5);
            for (int i = 0; i < n; ++i) {
                const auto& h = outputs.classification.results(i);
                auto position = BottomLabel(frame, scale);
                position.y -= cvRound(34 * (n - i - 1) * scale);
                Label(frame, h.class_id() + Score(h.score()), position, scale);
            }
            break;
        }
        case proto::TASK_SEMANTIC:
            if (!DrawSemantic(frame, outputs.semantic, scale)) return false;
            break;
        case proto::TASK_DEPTH:
            if (!DrawDepth(frame, outputs.depth, scale)) return false;
            break;
        default: return false;
    }
    preview->Clear();
    preview->mutable_header()->CopyFrom(source.header());
    preview->set_encoding("bgr8");
    preview->set_width(source.width());
    preview->set_height(source.height());
    preview->set_step(static_cast<uint32_t>(frame.step));
    preview->set_data(reinterpret_cast<const char*>(frame.data), frame.total() * frame.elemSize());
    return true;
}

}  // namespace autonomy::perception::base
