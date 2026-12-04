/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 */

#include "autonomy/perception/minicpm_tracker/minicpm_tracker_http.hpp"

#include <curl/curl.h>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <mutex>

namespace autonomy {
namespace perception {
namespace minicpm {
namespace {

size_t WriteCallback(char* data, size_t size, size_t count, void* user) {
    auto* out = static_cast<std::string*>(user);
    out->append(data, size * count);
    return size * count;
}

void GlobalInit() {
    static std::once_flag once;
    std::call_once(once, []() { curl_global_init(CURL_GLOBAL_DEFAULT); });
}

}  // namespace

MiniCpmHttpClient::MiniCpmHttpClient(std::string url, std::string instruction,
                                     int upload_width, int timeout_ms)
    : url_(std::move(url)),
      instruction_(std::move(instruction)),
      upload_width_(upload_width),
      timeout_ms_(timeout_ms) {}

bool MiniCpmHttpClient::ParseResponse(const std::string& text,
                                      MiniCpmResult* result) {
    result->ok = false;
    try {
        const auto json = nlohmann::json::parse(text);
        if (json.contains("error")) {
            result->error = json["error"].get<std::string>();
            return false;
        }
        result->waypoints.clear();
        const auto& waypoints = json.contains("waypoints")
                                    ? json["waypoints"]
                                    : json.value("trajectory", nlohmann::json::array());
        for (const auto& row : waypoints) {
            if (!row.is_array() || row.size() < 3) continue;
            result->waypoints.push_back({row[0].get<float>(),
                                         row[1].get<float>(),
                                         row[2].get<float>()});
        }
        if (json.contains("base_velocity")) {
            const auto& v = json["base_velocity"];
            result->vx = v[0].get<float>();
            result->vy = v[1].get<float>();
            result->wz = v[2].get<float>();
        } else if (!result->waypoints.empty()) {
            const auto& first = result->waypoints.front();
            result->vx = std::clamp(first[0] * 0.5f, -0.4f, 0.4f);
            result->wz = std::clamp(first[2] * 0.8f, -0.8f, 0.8f);
        }
        result->e2e_ms = json.value("e2e_ms", 0.0f);
        result->ok = true;
        return true;
    } catch (const std::exception& e) {
        result->error = e.what();
        return false;
    }
}

bool MiniCpmHttpClient::Predict(const cv::Mat& bgr,
                                MiniCpmResult* result) const {
    if (bgr.empty()) {
        result->error = "empty RGB frame";
        return false;
    }
    cv::Mat image = bgr;
    if (upload_width_ > 0 && image.cols != upload_width_) {
        const float scale = static_cast<float>(upload_width_) / image.cols;
        cv::resize(image, image, cv::Size(),
                   scale, scale, cv::INTER_AREA);
    }
    std::vector<uchar> jpeg;
    if (!cv::imencode(".jpg", image, jpeg)) {
        result->error = "JPEG encode failed";
        return false;
    }
    nlohmann::json payload;
    payload["instruction"] = instruction_;
    payload["transport"] = "jpeg";
    payload["image_height"] = image.rows;
    payload["image_width"] = image.cols;
    const std::string payload_text = payload.dump();

    GlobalInit();
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        result->error = "curl init failed";
        return false;
    }
    curl_mime* mime = curl_mime_init(curl);
    curl_mimepart* part = curl_mime_addpart(mime);
    curl_mime_name(part, "image");
    curl_mime_filename(part, "frame.jpg");
    curl_mime_type(part, "image/jpeg");
    curl_mime_data(part, reinterpret_cast<const char*>(jpeg.data()),
                   jpeg.size());
    part = curl_mime_addpart(mime);
    curl_mime_name(part, "json");
    curl_mime_type(part, "application/json");
    curl_mime_data(part, payload_text.c_str(), payload_text.size());

    std::string response;
    curl_easy_setopt(curl, CURLOPT_URL, url_.c_str());
    curl_easy_setopt(curl, CURLOPT_MIMEPOST, mime);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, WriteCallback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(timeout_ms_));
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT_MS, 1000L);
    const CURLcode code = curl_easy_perform(curl);
    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
    curl_mime_free(mime);
    curl_easy_cleanup(curl);
    if (code != CURLE_OK) {
        result->error = curl_easy_strerror(code);
        return false;
    }
    if (http_code < 200 || http_code >= 300) {
        result->error = "HTTP " + std::to_string(http_code);
        return false;
    }
    return ParseResponse(response, result);
}

}  // namespace minicpm
}  // namespace perception
}  // namespace autonomy
