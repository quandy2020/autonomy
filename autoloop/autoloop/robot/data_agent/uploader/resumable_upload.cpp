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
 * @file resumable_upload.cpp
 * @brief Resumable episode uploader supporting local staging and streaming HTTP/HTTPS PUT.
 */

#include "robot/data_agent/uploader/resumable_upload.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>

#ifdef AUTOLOOP_WITH_CURL
#include <curl/curl.h>
#endif

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace robot {
namespace {

bool IsHttpUrl(const std::string& s) {
    return s.rfind("http://", 0) == 0 || s.rfind("https://", 0) == 0;
}

#ifdef AUTOLOOP_WITH_CURL
size_t DiscardWrite(void*, size_t size, size_t nmemb, void*) {
    return size * nmemb;
}

size_t ReadFileCb(char* buffer, size_t size, size_t nitems, void* userdata) {
    return std::fread(buffer, size, nitems, static_cast<FILE*>(userdata));
}

common::Status PutFileHttp(const std::string& file_path,
                           const std::string& url) {
    std::string sha;
    if (!common::Sha256File(file_path, &sha)) {
        return common::Status::Error("sha256 " + file_path);
    }
    std::error_code ec;
    const uint64_t fsize = std::filesystem::file_size(file_path, ec);
    if (ec) {
        return common::Status::Error("stat " + file_path);
    }
    FILE* fp = std::fopen(file_path.c_str(), "rb");
    if (fp == nullptr) {
        return common::Status::Error("open " + file_path);
    }
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        std::fclose(fp);
        return common::Status::Error("curl_easy_init failed");
    }
    struct curl_slist* hdrs = nullptr;
    const std::string sha_hdr = "X-Content-SHA256: " + sha;
    hdrs = curl_slist_append(hdrs, sha_hdr.c_str());
    hdrs = curl_slist_append(hdrs, "Expect:");  // Avoid 100-continue stall.

    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_UPLOAD, 1L);
    curl_easy_setopt(curl, CURLOPT_READFUNCTION, ReadFileCb);
    curl_easy_setopt(curl, CURLOPT_READDATA, fp);
    curl_easy_setopt(curl, CURLOPT_INFILESIZE_LARGE,
                     static_cast<curl_off_t>(fsize));
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, DiscardWrite);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 60L);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    std::fclose(fp);

    if (rc != CURLE_OK || code < 200 || code >= 300) {
        return common::Status::Error("http put failed (" +
                                     std::to_string(code) + "): " +
                                     curl_easy_strerror(rc));
    }
    return common::Status::OK();
}
#endif

}  // namespace

common::Status ResumeCopy(const std::string& src_dir,
                          const std::string& dst_dir, uint64_t* offset) {
    auto files = common::ListFiles(src_dir);
    std::sort(files.begin(), files.end());
    const uint64_t start = offset != nullptr ? *offset : 0;

    if (IsHttpUrl(dst_dir)) {
#ifdef AUTOLOOP_WITH_CURL
        std::string base = dst_dir;
        if (!base.empty() && base.back() == '/') {
            base.pop_back();
        }
        uint64_t n = 0;
        for (const auto& f : files) {
            if (n < start) {
                ++n;
                continue;
            }
            const auto from = common::JoinPath(src_dir, f);
            auto st = PutFileHttp(from, base + "/" + f);
            if (!st.ok()) {
                if (offset) *offset = n;
                return st;
            }
            ++n;
        }
        if (offset) *offset = n;
        return common::Status::OK();
#else
        return common::Status::Error("built without libcurl");
#endif
    }

    if (!common::EnsureDirectory(dst_dir)) {
        return common::Status::Error("dst");
    }
    uint64_t n = 0;
    for (const auto& f : files) {
        const auto from = common::JoinPath(src_dir, f);
        const auto to = common::JoinPath(dst_dir, f);
        if (n < start && common::PathExists(to)) {
            ++n;
            continue;
        }
        const auto tmp = to + ".tmp";
        if (!common::CopyFile(from, tmp)) {
            std::error_code ec;
            std::filesystem::remove(tmp, ec);
            if (offset) *offset = n;
            return common::Status::Error("copy " + f);
        }
        std::error_code ec;
        std::filesystem::rename(tmp, to, ec);
        if (ec) {
            std::filesystem::remove(tmp, ec);
            if (offset) *offset = n;
            return common::Status::Error("rename " + f);
        }
        ++n;
    }
    if (offset) *offset = n;
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
