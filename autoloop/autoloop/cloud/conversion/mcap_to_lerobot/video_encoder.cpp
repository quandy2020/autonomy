/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *      http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/**
 * @file video_encoder.cpp
 * @brief LeRobot v2.1 deterministic video frame index and FFmpeg MP4 encoder.
 */

#include "cloud/conversion/mcap_to_lerobot/video_encoder.hpp"

#include <filesystem>
#include <sstream>

#ifdef AUTOLOOP_WITH_FFMPEG
extern "C" {
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libavutil/imgutils.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
}
#endif

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

bool VideoEncoder::FfmpegAvailable() {
#ifdef AUTOLOOP_WITH_FFMPEG
    return true;
#else
    return false;
#endif
}

common::Status VideoEncoder::Init() {
    ok_ = true;
    return common::Status::OK();
}

common::Status VideoEncoder::WriteFrameIndex(
    const std::string& out_dir, const std::string& feature_name,
    const std::vector<int64_t>& timestamps_ns,
    const std::vector<size_t>& frame_sizes, double fps) {
    if (out_dir.empty() || feature_name.empty() ||
        timestamps_ns.size() != frame_sizes.size()) {
        return common::Status::Error("invalid video index args");
    }
    const std::string dir =
        common::JoinPath(common::JoinPath(out_dir, "videos/chunk-000"),
                         feature_name);
    if (!common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir video dir");
    }
    std::ostringstream oss;
    const int64_t t0 = timestamps_ns.empty() ? 0 : timestamps_ns.front();
    for (size_t i = 0; i < timestamps_ns.size(); ++i) {
        const double ts = static_cast<double>(timestamps_ns[i] - t0) / 1e9;
        oss << "{\"frame_index\":" << i
            << ",\"monotonic_ns\":" << timestamps_ns[i]
            << ",\"timestamp\":" << ts << ",\"bytes\":" << frame_sizes[i]
            << "}\n";
    }
    const std::string idx = common::JoinPath(dir, "frames.jsonl");
    const std::string tmp = idx + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write video index");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, idx, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename video index");
    }
    std::ostringstream man;
    man << "{\"feature\":" << common::JsonString(feature_name)
        << ",\"frames\":" << timestamps_ns.size()
        << ",\"fps\":" << (fps > 0.0 ? fps : 10.0) << "}\n";
    if (!common::WriteFile(common::JoinPath(dir, "manifest.json"), man.str())) {
        return common::Status::Error("write video manifest");
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status VideoEncoder::EncodeRgbToMp4(
    const std::string& out_mp4_path, int width, int height, int fps,
    const std::vector<std::vector<uint8_t>>& rgb24_frames,
    std::string* codec_used) {
#ifndef AUTOLOOP_WITH_FFMPEG
    (void)out_mp4_path;
    (void)width;
    (void)height;
    (void)fps;
    (void)rgb24_frames;
    (void)codec_used;
    return common::Status::Error("built without FFmpeg");
#else
    if (out_mp4_path.empty() || width <= 0 || height <= 0 || (width % 2) != 0 ||
        (height % 2) != 0 || fps <= 0 || rgb24_frames.empty()) {
        return common::Status::Error("invalid mp4 encode arguments");
    }
    const size_t expected_bytes =
        static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;
    for (const auto& f : rgb24_frames) {
        if (f.size() != expected_bytes) {
            return common::Status::Error("rgb24 frame size mismatch");
        }
    }
    if (!common::EnsureDirectory(common::DirName(out_mp4_path))) {
        return common::Status::Error("mkdir mp4 parent failed");
    }

    // Prefer H.264, fall back to MPEG-4 part 2 for guaranteed MP4 container compatibility.
    const AVCodec* codec = avcodec_find_encoder(AV_CODEC_ID_H264);
    if (codec == nullptr) {
        codec = avcodec_find_encoder(AV_CODEC_ID_MPEG4);
    }
    if (codec == nullptr) {
        return common::Status::Error("no suitable MP4 video encoder found");
    }
    if (codec_used != nullptr) {
        *codec_used = codec->name ? codec->name : "unknown";
    }

    const std::string tmp_path = out_mp4_path + ".tmp.mp4";
    AVFormatContext* fmt_ctx = nullptr;
    AVCodecContext* enc_ctx = nullptr;
    AVFrame* yuv_frame = nullptr;
    AVPacket* pkt = nullptr;
    SwsContext* sws = nullptr;

    auto cleanup = [&](bool remove_tmp) {
        if (sws) sws_freeContext(sws);
        if (pkt) av_packet_free(&pkt);
        if (yuv_frame) av_frame_free(&yuv_frame);
        if (enc_ctx) avcodec_free_context(&enc_ctx);
        if (fmt_ctx) {
            if (fmt_ctx->pb && !(fmt_ctx->oformat->flags & AVFMT_NOFILE)) {
                avio_closep(&fmt_ctx->pb);
            }
            avformat_free_context(fmt_ctx);
        }
        if (remove_tmp) {
            std::error_code ec;
            std::filesystem::remove(tmp_path, ec);
        }
    };

    if (avformat_alloc_output_context2(&fmt_ctx, nullptr, "mp4",
                                       tmp_path.c_str()) < 0 ||
        fmt_ctx == nullptr) {
        cleanup(true);
        return common::Status::Error("avformat_alloc_output_context2 failed");
    }
    AVStream* stream = avformat_new_stream(fmt_ctx, nullptr);
    if (stream == nullptr) {
        cleanup(true);
        return common::Status::Error("avformat_new_stream failed");
    }
    enc_ctx = avcodec_alloc_context3(codec);
    if (enc_ctx == nullptr) {
        cleanup(true);
        return common::Status::Error("avcodec_alloc_context3 failed");
    }
    enc_ctx->codec_id = codec->id;
    enc_ctx->width = width;
    enc_ctx->height = height;
    enc_ctx->time_base = AVRational{1, fps};
    enc_ctx->framerate = AVRational{fps, 1};
    enc_ctx->gop_size = fps;
    enc_ctx->max_b_frames = 0;
    enc_ctx->pix_fmt = AV_PIX_FMT_YUV420P;
    enc_ctx->bit_rate = 400000;
    if (fmt_ctx->oformat->flags & AVFMT_GLOBALHEADER) {
        enc_ctx->flags |= AV_CODEC_FLAG_GLOBAL_HEADER;
    }
    if (codec->id == AV_CODEC_ID_H264) {
        av_opt_set(enc_ctx->priv_data, "preset", "ultrafast", 0);
    }

    if (avcodec_open2(enc_ctx, codec, nullptr) < 0) {
        cleanup(true);
        return common::Status::Error("avcodec_open2 failed");
    }
    if (avcodec_parameters_from_context(stream->codecpar, enc_ctx) < 0) {
        cleanup(true);
        return common::Status::Error("avcodec_parameters_from_context failed");
    }
    stream->time_base = enc_ctx->time_base;

    if (!(fmt_ctx->oformat->flags & AVFMT_NOFILE)) {
        if (avio_open(&fmt_ctx->pb, tmp_path.c_str(), AVIO_FLAG_WRITE) < 0) {
            cleanup(true);
            return common::Status::Error("avio_open failed");
        }
    }
    if (avformat_write_header(fmt_ctx, nullptr) < 0) {
        cleanup(true);
        return common::Status::Error("avformat_write_header failed");
    }

    yuv_frame = av_frame_alloc();
    pkt = av_packet_alloc();
    sws = sws_getContext(width, height, AV_PIX_FMT_RGB24, width, height,
                         AV_PIX_FMT_YUV420P, SWS_BILINEAR, nullptr, nullptr,
                         nullptr);
    if (!yuv_frame || !pkt || !sws) {
        cleanup(true);
        return common::Status::Error("allocate frame/packet/sws failed");
    }
    yuv_frame->format = enc_ctx->pix_fmt;
    yuv_frame->width = width;
    yuv_frame->height = height;
    if (av_frame_get_buffer(yuv_frame, 32) < 0) {
        cleanup(true);
        return common::Status::Error("av_frame_get_buffer failed");
    }

    auto drain_packets = [&]() -> bool {
        while (true) {
            const int rc = avcodec_receive_packet(enc_ctx, pkt);
            if (rc == AVERROR(EAGAIN) || rc == AVERROR_EOF) {
                return true;
            }
            if (rc < 0) {
                return false;
            }
            av_packet_rescale_ts(pkt, enc_ctx->time_base, stream->time_base);
            pkt->stream_index = stream->index;
            const int wrc = av_interleaved_write_frame(fmt_ctx, pkt);
            av_packet_unref(pkt);
            if (wrc < 0) {
                return false;
            }
        }
    };

    for (size_t i = 0; i < rgb24_frames.size(); ++i) {
        if (av_frame_make_writable(yuv_frame) < 0) {
            cleanup(true);
            return common::Status::Error("av_frame_make_writable failed");
        }
        const uint8_t* src_slices[1] = {rgb24_frames[i].data()};
        const int src_stride[1] = {width * 3};
        sws_scale(sws, src_slices, src_stride, 0, height, yuv_frame->data,
                  yuv_frame->linesize);
        yuv_frame->pts = static_cast<int64_t>(i);
        if (avcodec_send_frame(enc_ctx, yuv_frame) < 0 || !drain_packets()) {
            cleanup(true);
            return common::Status::Error("encode frame failed");
        }
    }
    if (avcodec_send_frame(enc_ctx, nullptr) < 0 || !drain_packets()) {
        cleanup(true);
        return common::Status::Error("flush encoder failed");
    }
    if (av_write_trailer(fmt_ctx) < 0) {
        cleanup(true);
        return common::Status::Error("av_write_trailer failed");
    }

    cleanup(false);
    std::error_code ec;
    std::filesystem::rename(tmp_path, out_mp4_path, ec);
    if (ec) {
        std::filesystem::remove(tmp_path, ec);
        return common::Status::Error("rename mp4 failed");
    }
    ok_ = true;
    return common::Status::OK();
#endif
}

}  // namespace cloud
}  // namespace autoloop
