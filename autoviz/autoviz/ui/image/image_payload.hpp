/******************************************************************************
 * Copyright 2026 The Openbot Authors (duyongquan)
 *****************************************************************************/

#pragma once

#include <QImage>
#include <QtGlobal>

#include <string>

namespace autoviz::image {

class VideoStreamDecoder;

struct DecodedImagePayload {
  QImage image;
  qint64 timestamp_ns = 0;
};

/** Decode a raw or Autolink-framed image and its stamp in one pass.
 * The returned image owns its pixels. A stream decoder is only needed for video.
 */
DecodedImagePayload DecodeImagePayload(const std::string& message_type,
                                       const std::string& payload,
                                       VideoStreamDecoder* decoder);

}  // namespace autoviz::image
