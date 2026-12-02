/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#include "autoviz/ui/image/image_payload.hpp"

#include <QByteArray>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QVariant>

#include <cstddef>
#include <limits>
#include <string_view>
#include <utility>

#include "autoviz/common/interaction/channel_payload.hpp"
#include "autoviz/commsgs/message_type_utils.hpp"
#include "autoviz/plugins/displays/image/image_utils.hpp"
#include "autoviz/ui/image/image_video_decoder.hpp"

namespace autoviz::image {
namespace {

constexpr qint64 kNanosecondsPerSecond = 1000000000LL;

qint64 HeaderTimestampNs(const automsgs::msgs::std_msgs::Header& header) {
  return header.stamp().sec() * kNanosecondsPerSecond + header.stamp().nanosec();
}

template <typename Message>
bool Parse(std::string_view bytes, Message& message) {
  return !bytes.empty() && bytes.size() <= std::numeric_limits<int>::max() &&
         message.ParseFromArray(bytes.data(), static_cast<int>(bytes.size()));
}

DecodedImagePayload DecodeRaw(std::string_view bytes) {
  automsgs::msgs::sensor_msgs::Image message;
  if (!Parse(bytes, message)) {
    return {};
  }
  QImage frame = display::imageFromProto(message);
  if (frame.isNull()) {
    return {};
  }
  return {std::move(frame), HeaderTimestampNs(message.header())};
}

DecodedImagePayload DecodeVideoJson(std::string_view bytes,
                                    VideoStreamDecoder& decoder) {
  const auto document = QJsonDocument::fromJson(QByteArray::fromRawData(
      bytes.data(), static_cast<qsizetype>(bytes.size())));
  if (!document.isObject()) {
    return {};
  }
  const auto root = document.object();
  const auto format = root.value(QStringLiteral("format")).toString();
  QByteArray data;
  const auto payload = root.value(QStringLiteral("data"));
  if (payload.isString()) {
    data = QByteArray::fromBase64(payload.toString().toUtf8());
  } else if (payload.isArray()) {
    const auto array = payload.toArray();
    data.reserve(array.size());
    for (const auto& value : array) {
      data.append(static_cast<char>(value.toInt()));
    }
  }
  if (data.isEmpty()) {
    return {};
  }
  QImage frame = decoder.decodePacket(
      format, reinterpret_cast<const std::byte*>(data.constData()), data.size());
  if (frame.isNull()) {
    return {};
  }
  const auto stamp = root.value(QStringLiteral("timestamp")).toObject();
  const qint64 sec = stamp.value(QStringLiteral("sec")).toVariant().toLongLong();
  const qint64 ns = stamp.value(QStringLiteral("nsec")).toVariant().toLongLong();
  const bool valid = ns >= 0 && ns < kNanosecondsPerSecond &&
      sec >= std::numeric_limits<qint64>::min() / kNanosecondsPerSecond &&
      sec <= (std::numeric_limits<qint64>::max() - ns) / kNanosecondsPerSecond;
  return {std::move(frame), valid ? sec * kNanosecondsPerSecond + ns : 0};
}

}  // namespace

DecodedImagePayload DecodeImagePayload(const std::string& message_type,
                                       const std::string& payload,
                                       VideoStreamDecoder* decoder) {
  const std::string_view bytes = integration::ChannelPayloadView(payload);
  const bool framed = bytes.data() != payload.data();
  if (isVideoMessageType(message_type)) {
    if (decoder == nullptr || bytes.empty()) {
      return {};
    }
    if (bytes.front() == '{') {
      return DecodeVideoJson(bytes, *decoder);
    }
    return {decoder->decodePacket(
        QStringLiteral("h264"), reinterpret_cast<const std::byte*>(bytes.data()),
        bytes.size()), 0};
  }
  const bool unknown = message_type.empty();
  if (unknown || message_type == "sensor_msgs/Image" ||
      commsgs::MessageTypesCompatible(message_type,
                                      "automsgs.msgs.sensor_msgs.Image")) {
    auto frame = DecodeRaw(bytes);
    if (frame.image.isNull() && framed) {
      frame = DecodeRaw(payload);
    }
    if (!frame.image.isNull() || !unknown) {
      return frame;
    }
  }
  if (!unknown && message_type != "sensor_msgs/CompressedImage" &&
      !commsgs::MessageTypesCompatible(
          message_type, "automsgs.msgs.sensor_msgs.CompressedImage")) {
    return {};
  }
  automsgs::msgs::sensor_msgs::CompressedImage message;
  if (!Parse(bytes, message) && !(framed && Parse(payload, message))) {
    return {};
  }
  const QString format = QString::fromStdString(message.format()).trimmed().toLower();
  QImage frame;
  if (isVideoFormat(format)) {
    if (decoder == nullptr) {
      return {};
    }
    frame = decoder->decodePacket(
        format, reinterpret_cast<const std::byte*>(message.data().data()),
        message.data().size());
  } else {
    frame = display::compressedImageFromProto(message);
  }
  if (frame.isNull()) {
    return {};
  }
  return {std::move(frame), HeaderTimestampNs(message.header())};
}

}  // namespace autoviz::image
