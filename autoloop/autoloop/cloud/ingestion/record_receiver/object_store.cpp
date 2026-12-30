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
 * @file object_store.cpp
 * @brief Atomic POSIX IObjectStore backend with path traversal protection and SHA-256 verification.
 */

#include "cloud/ingestion/record_receiver/object_store.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>

#ifdef AUTOLOOP_WITH_CURL
#include <curl/curl.h>
#endif

#include "common/base/hash_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

LocalPosixObjectStore::LocalPosixObjectStore(std::string root_dir)
    : root_dir_(std::move(root_dir)) {}

bool LocalPosixObjectStore::ResolveSafe(const std::string& key,
                                        std::string* full_path) const {
    if (root_dir_.empty() || key.empty() || key.front() == '/' ||
        key.find('\\') != std::string::npos ||
        key.find("..") != std::string::npos) {
        return false;
    }
    *full_path = common::JoinPath(root_dir_, key);
    return true;
}

common::Status LocalPosixObjectStore::PutFile(
    const std::string& key, const std::string& local_src_path,
    const std::string& expected_sha256) {
    std::string dst;
    if (!ResolveSafe(key, &dst)) {
        return common::Status::Error("unsafe object key");
    }
    if (!expected_sha256.empty()) {
        std::string actual;
        if (!common::Sha256File(local_src_path, &actual) ||
            !common::ConstantTimeEquals(actual, expected_sha256)) {
            return common::Status::Error("object sha256 mismatch");
        }
    }
    const std::string parent = common::DirName(dst);
    if (!common::EnsureDirectory(parent)) {
        return common::Status::Error("mkdir object parent failed");
    }
    const std::string tmp = dst + ".tmp";
    if (!common::CopyFile(local_src_path, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("copy object failed");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dst, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename object failed");
    }
    return common::Status::OK();
}

common::Status LocalPosixObjectStore::GetFile(
    const std::string& key, const std::string& local_dst_path) const {
    std::string src;
    if (!ResolveSafe(key, &src) || !common::PathExists(src)) {
        return common::Status::Error("object not found");
    }
    if (!common::EnsureDirectory(common::DirName(local_dst_path))) {
        return common::Status::Error("mkdir dst failed");
    }
    const std::string tmp = local_dst_path + ".tmp";
    if (!common::CopyFile(src, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("copy object failed");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, local_dst_path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename dst failed");
    }
    return common::Status::OK();
}

bool LocalPosixObjectStore::Exists(const std::string& key) const {
    std::string full;
    return ResolveSafe(key, &full) && common::PathExists(full);
}

common::Status LocalPosixObjectStore::Delete(const std::string& key) {
    std::string full;
    if (!ResolveSafe(key, &full)) {
        return common::Status::Error("unsafe object key");
    }
    std::error_code ec;
    std::filesystem::remove(full, ec);
    return ec ? common::Status::Error("delete object failed")
              : common::Status::OK();
}

std::vector<std::string> LocalPosixObjectStore::List(
    const std::string& prefix) const {
    std::vector<std::string> out;
    if (root_dir_.empty() || !std::filesystem::exists(root_dir_)) {
        return out;
    }
    const std::filesystem::path root(root_dir_);
    for (const auto& entry :
         std::filesystem::recursive_directory_iterator(root)) {
        if (!entry.is_regular_file()) continue;
        std::error_code ec;
        const auto rel =
            std::filesystem::relative(entry.path(), root, ec).generic_string();
        if (!ec && rel.rfind(prefix, 0) == 0) {
            out.push_back(rel);
        }
    }
    std::sort(out.begin(), out.end());
    return out;
}

namespace {

constexpr char kEmptyPayloadSha256[] =
    "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855";

std::string CurrentUtcAmzDate() {
    const std::time_t now = std::time(nullptr);
    std::tm utc{};
    gmtime_r(&now, &utc);
    char buf[32] = {};
    std::strftime(buf, sizeof(buf), "%Y%m%dT%H%M%SZ", &utc);
    return std::string(buf);
}

std::string UriEncode(const std::string& input, bool encode_slash) {
    static constexpr char kHex[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(input.size() * 2U);
    for (unsigned char c : input) {
        const bool unreserved =
            (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '~' ||
            c == '.';
        if (unreserved || (!encode_slash && c == '/')) {
            out.push_back(static_cast<char>(c));
        } else {
            out.push_back('%');
            out.push_back(kHex[c >> 4U]);
            out.push_back(kHex[c & 0x0FU]);
        }
    }
    return out;
}

bool IsSafeS3Key(const std::string& key) {
    return !key.empty() && key.front() != '/' &&
           key.find('\\') == std::string::npos &&
           key.find("..") == std::string::npos;
}

#ifdef AUTOLOOP_WITH_CURL
size_t S3DiscardWrite(void*, size_t size, size_t nmemb, void*) {
    return size * nmemb;
}

size_t S3StringWrite(void* ptr, size_t size, size_t nmemb, void* userdata) {
    const size_t n = size * nmemb;
    static_cast<std::string*>(userdata)->append(static_cast<const char*>(ptr),
                                                n);
    return n;
}

size_t S3FileWrite(void* ptr, size_t size, size_t nmemb, void* stream) {
    return std::fwrite(ptr, size, nmemb, static_cast<FILE*>(stream));
}

size_t S3FileRead(char* ptr, size_t size, size_t nmemb, void* stream) {
    return std::fread(ptr, size, nmemb, static_cast<FILE*>(stream));
}

void ApplyS3CurlTls(CURL* curl, const S3Config& cfg) {
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, cfg.timeout_sec);
    if (!cfg.ca_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, cfg.ca_cert_pem.c_str());
    }
    if (!cfg.client_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLCERT, cfg.client_cert_pem.c_str());
    }
    if (!cfg.client_key_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLKEY, cfg.client_key_pem.c_str());
    }
    if (!cfg.verify_tls_peer) {
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 0L);
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 0L);
    }
}

struct curl_slist* BuildS3CurlHeaders(const SigV4Headers& h) {
    struct curl_slist* hdrs = nullptr;
    const std::string host_h = "Host: " + h.host;
    const std::string date_h = "x-amz-date: " + h.amz_date;
    const std::string sha_h = "x-amz-content-sha256: " + h.payload_sha256;
    const std::string auth_h = "Authorization: " + h.authorization;
    hdrs = curl_slist_append(hdrs, host_h.c_str());
    hdrs = curl_slist_append(hdrs, date_h.c_str());
    hdrs = curl_slist_append(hdrs, sha_h.c_str());
    hdrs = curl_slist_append(hdrs, auth_h.c_str());
    hdrs = curl_slist_append(hdrs, "Expect:");
    return hdrs;
}
#endif

}  // namespace

bool S3CompatibleObjectStore::Available() {
#ifdef AUTOLOOP_WITH_CURL
    return true;
#else
    return false;
#endif
}

S3CompatibleObjectStore::S3CompatibleObjectStore(S3Config config)
    : cfg_(std::move(config)) {
    while (!cfg_.endpoint_url.empty() && cfg_.endpoint_url.back() == '/') {
        cfg_.endpoint_url.pop_back();
    }
}

std::string S3CompatibleObjectStore::ExtractHost() const {
    const auto scheme_end = cfg_.endpoint_url.find("://");
    const size_t start =
        scheme_end == std::string::npos ? 0U : scheme_end + 3U;
    const auto slash = cfg_.endpoint_url.find('/', start);
    return slash == std::string::npos
               ? cfg_.endpoint_url.substr(start)
               : cfg_.endpoint_url.substr(start, slash - start);
}

bool S3CompatibleObjectStore::BuildObjectUrl(
    const std::string& key, std::string* url_out,
    std::string* canonical_uri_out) const {
    if (cfg_.endpoint_url.empty() || cfg_.bucket.empty() || !IsSafeS3Key(key)) {
        return false;
    }
    const std::string uri =
        "/" + UriEncode(cfg_.bucket, true) + "/" + UriEncode(key, false);
    *canonical_uri_out = uri;
    *url_out = cfg_.endpoint_url + uri;
    return true;
}

SigV4Headers S3CompatibleObjectStore::BuildSigV4Headers(
    const std::string& method, const std::string& host,
    const std::string& canonical_uri, const std::string& canonical_query,
    const std::string& payload_sha256, const std::string& region,
    const std::string& access_key, const std::string& secret_key,
    const std::string& amz_date_utc) {
    const std::string amz_date =
        amz_date_utc.size() >= 8 ? amz_date_utc : CurrentUtcAmzDate();
    const std::string date_stamp = amz_date.substr(0, 8);
    const std::string signed_headers = "host;x-amz-content-sha256;x-amz-date";

    std::ostringstream canonical_req;
    canonical_req << method << "\n"
                  << canonical_uri << "\n"
                  << canonical_query << "\n"
                  << "host:" << host << "\n"
                  << "x-amz-content-sha256:" << payload_sha256 << "\n"
                  << "x-amz-date:" << amz_date << "\n"
                  << "\n"
                  << signed_headers << "\n"
                  << payload_sha256;
    const std::string canonical_hash = common::Sha256Hex(canonical_req.str());

    const std::string scope = date_stamp + "/" + region + "/s3/aws4_request";
    std::ostringstream string_to_sign;
    string_to_sign << "AWS4-HMAC-SHA256\n"
                   << amz_date << "\n"
                   << scope << "\n"
                   << canonical_hash;

    const std::string k_secret = "AWS4" + secret_key;
    const auto k_date = common::HmacSha256Raw(k_secret, date_stamp);
    const auto k_region = common::HmacSha256Raw(
        std::string_view(reinterpret_cast<const char*>(k_date.data()),
                         k_date.size()),
        region);
    const auto k_service = common::HmacSha256Raw(
        std::string_view(reinterpret_cast<const char*>(k_region.data()),
                         k_region.size()),
        "s3");
    const auto k_signing = common::HmacSha256Raw(
        std::string_view(reinterpret_cast<const char*>(k_service.data()),
                         k_service.size()),
        "aws4_request");
    const std::string sig = common::HmacSha256Hex(
        std::string_view(reinterpret_cast<const char*>(k_signing.data()),
                         k_signing.size()),
        string_to_sign.str());

    SigV4Headers out;
    out.host = host;
    out.amz_date = amz_date;
    out.payload_sha256 = payload_sha256;
    out.authorization = "AWS4-HMAC-SHA256 Credential=" + access_key + "/" +
                        scope + ", SignedHeaders=" + signed_headers +
                        ", Signature=" + sig;
    return out;
}

common::Status S3CompatibleObjectStore::PutFile(
    const std::string& key, const std::string& local_src_path,
    const std::string& expected_sha256) {
#ifndef AUTOLOOP_WITH_CURL
    (void)key;
    (void)local_src_path;
    (void)expected_sha256;
    return common::Status::Error("S3 store built without libcurl");
#else
    std::string url;
    std::string uri;
    if (!BuildObjectUrl(key, &url, &uri)) {
        return common::Status::Error("invalid S3 config or unsafe key");
    }
    std::string actual_sha;
    if (!common::Sha256File(local_src_path, &actual_sha)) {
        return common::Status::Error("failed to hash local source");
    }
    if (!expected_sha256.empty() &&
        !common::ConstantTimeEquals(actual_sha, expected_sha256)) {
        return common::Status::Error("object sha256 mismatch");
    }
    std::error_code ec;
    const uint64_t fsize = std::filesystem::file_size(local_src_path, ec);
    if (ec) {
        return common::Status::Error("stat local source failed");
    }
    FILE* fp = std::fopen(local_src_path.c_str(), "rb");
    if (fp == nullptr) {
        return common::Status::Error("open local source failed");
    }

    const SigV4Headers sig =
        BuildSigV4Headers("PUT", ExtractHost(), uri, "", actual_sha,
                          cfg_.region, cfg_.access_key, cfg_.secret_key, "");
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        std::fclose(fp);
        return common::Status::Error("curl_easy_init failed");
    }
    struct curl_slist* hdrs = BuildS3CurlHeaders(sig);
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_UPLOAD, 1L);
    curl_easy_setopt(curl, CURLOPT_READFUNCTION, S3FileRead);
    curl_easy_setopt(curl, CURLOPT_READDATA, fp);
    curl_easy_setopt(curl, CURLOPT_INFILESIZE_LARGE,
                     static_cast<curl_off_t>(fsize));
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, S3DiscardWrite);
    ApplyS3CurlTls(curl, cfg_);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    std::fclose(fp);

    if (rc != CURLE_OK || code < 200 || code >= 300) {
        return common::Status::Error("S3 PUT failed: HTTP " +
                                     std::to_string(code));
    }
    return common::Status::OK();
#endif
}

common::Status S3CompatibleObjectStore::GetFile(
    const std::string& key, const std::string& local_dst_path) const {
#ifndef AUTOLOOP_WITH_CURL
    (void)key;
    (void)local_dst_path;
    return common::Status::Error("S3 store built without libcurl");
#else
    std::string url;
    std::string uri;
    if (!BuildObjectUrl(key, &url, &uri)) {
        return common::Status::Error("invalid S3 config or unsafe key");
    }
    if (!common::EnsureDirectory(common::DirName(local_dst_path))) {
        return common::Status::Error("mkdir dst failed");
    }
    const std::string tmp = local_dst_path + ".tmp";
    FILE* fp = std::fopen(tmp.c_str(), "wb");
    if (fp == nullptr) {
        return common::Status::Error("open tmp dst failed");
    }

    const SigV4Headers sig =
        BuildSigV4Headers("GET", ExtractHost(), uri, "", kEmptyPayloadSha256,
                          cfg_.region, cfg_.access_key, cfg_.secret_key, "");
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        std::fclose(fp);
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("curl_easy_init failed");
    }
    struct curl_slist* hdrs = BuildS3CurlHeaders(sig);
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, S3FileWrite);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, fp);
    ApplyS3CurlTls(curl, cfg_);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    std::fclose(fp);

    std::error_code ec;
    if (rc != CURLE_OK || code != 200) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("S3 GET failed: HTTP " +
                                     std::to_string(code));
    }
    std::filesystem::rename(tmp, local_dst_path, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename S3 dst failed");
    }
    return common::Status::OK();
#endif
}

bool S3CompatibleObjectStore::Exists(const std::string& key) const {
#ifndef AUTOLOOP_WITH_CURL
    (void)key;
    return false;
#else
    std::string url;
    std::string uri;
    if (!BuildObjectUrl(key, &url, &uri)) {
        return false;
    }
    const SigV4Headers sig =
        BuildSigV4Headers("HEAD", ExtractHost(), uri, "", kEmptyPayloadSha256,
                          cfg_.region, cfg_.access_key, cfg_.secret_key, "");
    CURL* curl = curl_easy_init();
    if (curl == nullptr) return false;
    struct curl_slist* hdrs = BuildS3CurlHeaders(sig);
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_NOBODY, 1L);
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    ApplyS3CurlTls(curl, cfg_);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    return rc == CURLE_OK && code == 200;
#endif
}

common::Status S3CompatibleObjectStore::Delete(const std::string& key) {
#ifndef AUTOLOOP_WITH_CURL
    (void)key;
    return common::Status::Error("S3 store built without libcurl");
#else
    std::string url;
    std::string uri;
    if (!BuildObjectUrl(key, &url, &uri)) {
        return common::Status::Error("invalid S3 config or unsafe key");
    }
    const SigV4Headers sig =
        BuildSigV4Headers("DELETE", ExtractHost(), uri, "", kEmptyPayloadSha256,
                          cfg_.region, cfg_.access_key, cfg_.secret_key, "");
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        return common::Status::Error("curl_easy_init failed");
    }
    struct curl_slist* hdrs = BuildS3CurlHeaders(sig);
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_CUSTOMREQUEST, "DELETE");
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, S3DiscardWrite);
    ApplyS3CurlTls(curl, cfg_);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    if (rc != CURLE_OK || (code != 200 && code != 204 && code != 404)) {
        return common::Status::Error("S3 DELETE failed: HTTP " +
                                     std::to_string(code));
    }
    return common::Status::OK();
#endif
}

std::vector<std::string> S3CompatibleObjectStore::List(
    const std::string& prefix) const {
    std::vector<std::string> keys;
#ifndef AUTOLOOP_WITH_CURL
    (void)prefix;
    return keys;
#else
    if (cfg_.endpoint_url.empty() || cfg_.bucket.empty()) {
        return keys;
    }
    const std::string uri = "/" + UriEncode(cfg_.bucket, true);
    const std::string query =
        "list-type=2&prefix=" + UriEncode(prefix, true);
    const std::string url = cfg_.endpoint_url + uri + "?" + query;
    const SigV4Headers sig =
        BuildSigV4Headers("GET", ExtractHost(), uri, query, kEmptyPayloadSha256,
                          cfg_.region, cfg_.access_key, cfg_.secret_key, "");
    CURL* curl = curl_easy_init();
    if (curl == nullptr) return keys;
    struct curl_slist* hdrs = BuildS3CurlHeaders(sig);
    std::string xml;
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
    curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, S3StringWrite);
    curl_easy_setopt(curl, CURLOPT_WRITEDATA, &xml);
    ApplyS3CurlTls(curl, cfg_);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    if (rc != CURLE_OK || code != 200) {
        return keys;
    }

    size_t pos = 0;
    constexpr char kOpen[] = "<Key>";
    constexpr char kClose[] = "</Key>";
    while (true) {
        const size_t s = xml.find(kOpen, pos);
        if (s == std::string::npos) break;
        const size_t e = xml.find(kClose, s + sizeof(kOpen) - 1);
        if (e == std::string::npos) break;
        keys.push_back(xml.substr(s + sizeof(kOpen) - 1,
                                  e - (s + sizeof(kOpen) - 1)));
        pos = e + sizeof(kClose) - 1;
    }
    std::sort(keys.begin(), keys.end());
    return keys;
#endif
}

}  // namespace cloud
}  // namespace autoloop
