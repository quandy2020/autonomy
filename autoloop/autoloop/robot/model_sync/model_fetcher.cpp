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

#include "robot/model_sync/model_fetcher.hpp"

#include <cstdio>
#include <filesystem>

#ifdef AUTOLOOP_WITH_CURL
#include <curl/curl.h>
#endif

#include "common/base/path_util.hpp"

namespace autoloop {
namespace robot {
namespace {

bool IsHttpUrl(const std::string& s) {
    return s.rfind("http://", 0) == 0 || s.rfind("https://", 0) == 0;
}

#ifdef AUTOLOOP_WITH_CURL
size_t WriteCallback(void* ptr, size_t size, size_t nmemb, void* stream) {
    return std::fwrite(ptr, size, nmemb, static_cast<FILE*>(stream));
}

common::Status FetchHttp(const std::string& url, const std::string& tmp_path,
                         const std::string& ca_cert_pem,
                         const std::string& client_cert_pem,
                         const std::string& client_key_pem) {
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        return common::Status::Error("curl_easy_init failed");
    }
    FILE* fp = std::fopen(tmp_path.c_str(), "wb");
    if (fp == nullptr) {
        curl_easy_cleanup(curl);
        return common::Status::Error("open tmp failed");
    }
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, WriteCallback);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, fp);
    curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
    curl_easy_setopt(curl, CURLOPT_FAILONERROR, 1L);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 60L);
    if (!ca_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, ca_cert_pem.c_str());
    }
    if (!client_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLCERT, client_cert_pem.c_str());
    }
    if (!client_key_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLKEY, client_key_pem.c_str());
    }
    const CURLcode rc = curl_easy_perform(curl);
    long http_code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &http_code);
    std::fclose(fp);
    curl_easy_cleanup(curl);
    if (rc != CURLE_OK || (http_code >= 400 && http_code != 0)) {
        std::error_code ec;
        std::filesystem::remove(tmp_path, ec);
        return common::Status::Error(std::string("http fetch failed: ") +
                                     curl_easy_strerror(rc));
    }
    return common::Status::OK();
}
#endif

}  // namespace

common::Status FetchModel(const std::string& src, const std::string& dst,
                          const std::string& ca_cert_pem,
                          const std::string& client_cert_pem,
                          const std::string& client_key_pem) {
    if (src.empty() || dst.empty()) {
        return common::Status::Error("empty path");
    }
    if (!common::EnsureDirectory(common::DirName(dst))) {
        return common::Status::Error("dst dir");
    }
    const std::string tmp = dst + ".tmp";
    if (IsHttpUrl(src)) {
#ifdef AUTOLOOP_WITH_CURL
        auto st = FetchHttp(src, tmp, ca_cert_pem, client_cert_pem,
                            client_key_pem);
        if (!st.ok()) {
            return st;
        }
#else
        (void)ca_cert_pem;
        (void)client_cert_pem;
        (void)client_key_pem;
        return common::Status::Error("built without libcurl");
#endif
    } else if (!common::CopyFile(src, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("copy");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dst, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename");
    }
    return common::Status::OK();
}

}  // namespace robot
}  // namespace autoloop
