/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/ui/image/image_payload.hpp"

#include <cstdint>
#include <QBuffer>
#include <QCoreApplication>

#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

#include <automsgs/msgs/sensor_msgs/compressed_image.pb.h>
#include <automsgs/msgs/sensor_msgs/image.pb.h>

#include "autolink/message/message_header.hpp"

namespace {

using autoviz::image::DecodeImagePayload;
using automsgs::msgs::sensor_msgs::CompressedImage;
using automsgs::msgs::sensor_msgs::Image;

constexpr char kRaw[] = "automsgs.msgs.sensor_msgs.Image";
constexpr char kCompressed[] = "automsgs.msgs.sensor_msgs.CompressedImage";
int failures = 0;

void Check(bool condition, const char* message) {
  if (!condition) {
    std::fprintf(stderr, "FAIL: %s\n", message);
    ++failures;
  }
}

std::string Frame(const std::string& body) {
  autolink::message::MessageHeader header;
  header.set_content_size(static_cast<uint32_t>(body.size()));
  std::string payload(sizeof(header), '\0');
  std::memcpy(payload.data(), &header, sizeof(header));
  return payload + body + "ignored frame trailer";
}

void CheckPixels(const QImage& image, bool bgr, bool second_row) {
  Check(image.format() == QImage::Format_RGB32 && image.size() == QSize(3, 2),
        "display frame uses the original size and RGB32");
  if (image.isNull()) return;
  Check(image.pixel(0, 0) == (bgr ? qRgb(3, 2, 1) : qRgb(1, 2, 3)),
        "first pixel uses the correct channel order");
  Check(image.pixel(2, 0) == (bgr ? qRgb(9, 8, 7) : qRgb(7, 8, 9)),
        "right-edge pixel is intact");
  const QRgb expected = !second_row ? qRgb(0, 0, 0)
                       : bgr ? qRgb(12, 11, 10) : qRgb(10, 11, 12);
  Check(image.pixel(0, 1) == expected, "padding or missing rows are handled");
}

void TestRaw() {
  Image m;
  m.set_width(3);
  m.set_height(2);
  m.mutable_header()->mutable_stamp()->set_sec(42);
  m.mutable_header()->mutable_stamp()->set_nanosec(128);
  const char bytes[] = {1,2,3, 4,5,6, 7,8,9, 93,94,
                        10,11,12, 13,14,15, 16,17,18, 97,98};
  for (bool bgr : {false, true}) {
    m.set_encoding(bgr ? "BGR8" : "rgb8");
    m.set_step(11);
    m.set_data(bytes, sizeof(bytes));
    auto data = m.SerializeAsString();
    const auto raw = DecodeImagePayload(kRaw, data, nullptr);
    const auto framed = DecodeImagePayload("sensor_msgs/Image", Frame(data), nullptr);
    data.assign(data.size(), 'x');
    CheckPixels(raw.image, bgr, true);
    CheckPixels(framed.image, bgr, true);
    Check(raw.timestamp_ns == 42000000128LL && framed.timestamp_ns == raw.timestamp_ns,
          "timestamp comes from the decoded protobuf in both framing modes");
    m.set_data(bytes, 20);  // Missing only last-row padding.
    CheckPixels(DecodeImagePayload("", m.SerializeAsString(), nullptr).image, bgr, true);
    m.set_data(bytes, 15);  // The second row is incomplete.
    CheckPixels(DecodeImagePayload(kRaw, m.SerializeAsString(), nullptr).image, bgr, false);
    m.set_step(0);  // Legacy tightly packed rows with no explicit stride.
    std::string tight(bytes, 9);
    tight.append(bytes + 11, 9);
    m.set_data(tight);
    CheckPixels(DecodeImagePayload(kRaw, m.SerializeAsString(), nullptr).image, bgr, true);
    m.set_step(8);
    Check(DecodeImagePayload(kRaw, m.SerializeAsString(), nullptr).image.isNull(),
          "insufficient stride is rejected");
  }
  m.set_step(0);
  m.set_width(std::numeric_limits<uint32_t>::max());
  Check(DecodeImagePayload(kRaw, m.SerializeAsString(), nullptr).image.isNull(),
        "invalid width does not overflow when computing row size");
}

void TestCompressed() {
  QImage image(5, 4, QImage::Format_RGB32);
  image.fill(qRgb(29, 183, 93));
  QByteArray png;
  QBuffer buffer(&png);
  Check(buffer.open(QIODevice::WriteOnly) && image.save(&buffer, "PNG"), "fixture PNG encoded");
  CompressedImage m;
  m.set_format("png");
  m.set_data(png.constData(), static_cast<size_t>(png.size()));
  m.mutable_header()->mutable_stamp()->set_sec(7);
  m.mutable_header()->mutable_stamp()->set_nanosec(32);
  const auto p = m.SerializeAsString();
  for (const auto& raw : {p, Frame(p)}) {
    for (const auto& type : {std::string(kCompressed), std::string()}) {
      const auto d = DecodeImagePayload(type, raw, nullptr);
      Check(d.image == image && d.timestamp_ns == 7000000032LL,
            "compressed pixels and timestamp survive known and unknown discovery types");
    }
  }
  m.set_data("not a real PNG");
  const auto bad = DecodeImagePayload(kCompressed, Frame(m.SerializeAsString()), nullptr);
  Check(bad.image.isNull() && bad.timestamp_ns == 0, "malformed images do not return a stamp");
  Check(DecodeImagePayload("foreign.Type", p, nullptr).image.isNull(), "unrelated schema is rejected");
}

}  // namespace

int main(int argc, char** argv) {
  QCoreApplication app(argc, argv);
  TestRaw();
  TestCompressed();
  if (failures == 0) std::puts("Image payload tests passed.");
  return failures != 0;
}
