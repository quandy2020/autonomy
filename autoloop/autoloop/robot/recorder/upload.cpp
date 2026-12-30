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
 * @file upload.cpp
 * @brief Policy-gated atomic episode uploader supporting both local dir and streaming HTTP(S) PUT.
 */

#include "robot/recorder/upload.hpp"

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <vector>

#ifdef AUTOLOOP_WITH_CURL
#include <curl/curl.h>
#endif

#include "nlohmann/json.hpp"

#include "autolink/common/file.hpp"
#include "common/base/hash_util.hpp"
#include "robot/recorder/hash_chain.hpp"

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

bool IsHttpUrl(const std::string& s) {
    return s.rfind("http://", 0) == 0 || s.rfind("https://", 0) == 0;
}

bool IsSafeStem(const std::string& stem) {
    return !stem.empty() && stem.find('/') == std::string::npos &&
           stem.find('\\') == std::string::npos &&
           stem.find("..") == std::string::npos;
}

int PriorityRank(const std::string& p) {
    if (p == "PRIORITY_P0" || p == "P0") return 0;
    if (p == "PRIORITY_P1" || p == "P1") return 1;
    if (p == "PRIORITY_P2" || p == "P2") return 2;
    return 3;
}

uint64_t FileSizeOrZero(const std::string& path) {
    std::error_code ec;
    const auto sz = std::filesystem::file_size(path, ec);
    return ec ? 0ULL : static_cast<uint64_t>(sz);
}

std::string HexSha256File(const std::string& path) {
    std::string out;
    if (!common::Sha256File(path, &out)) {
        return {};
    }
    return out;
}

#ifdef AUTOLOOP_WITH_CURL
size_t DiscardWrite(void*, size_t size, size_t nmemb, void*) {
    return size * nmemb;
}

size_t ReadFileCb(char* buffer, size_t size, size_t nitems, void* userdata) {
    return std::fread(buffer, size, nitems, static_cast<FILE*>(userdata));
}

struct HeaderProbeState {
    uint64_t offset{0};
    bool complete{false};
    std::string sha256;
};

size_t CaptureProbeHeaders(char* buffer, size_t size, size_t nitems,
                           void* userdata) {
    const size_t total = size * nitems;
    auto* st = static_cast<HeaderProbeState*>(userdata);
    std::string line(buffer, total);
    while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
        line.pop_back();
    }
    const auto colon = line.find(':');
    if (colon != std::string::npos) {
        std::string key = line.substr(0, colon);
        std::transform(key.begin(), key.end(), key.begin(), [](unsigned char c) {
            return static_cast<char>(std::tolower(c));
        });
        std::string val = line.substr(colon + 1);
        size_t s = 0;
        while (s < val.size() && (val[s] == ' ' || val[s] == '\t')) ++s;
        val = val.substr(s);
        if (key == "x-upload-offset") {
            try {
                st->offset = std::stoull(val);
            } catch (...) {
            }
        } else if (key == "x-upload-complete") {
            st->complete = (val == "1" || val == "true");
        } else if (key == "x-content-sha256") {
            st->sha256 = val;
        }
    }
    return total;
}

void ApplyTlsAndThrottle(CURL* curl, const UploadPolicy& policy) {
    if (policy.max_bytes_per_sec > 0) {
        curl_easy_setopt(curl, CURLOPT_MAX_SEND_SPEED_LARGE,
                         static_cast<curl_off_t>(policy.max_bytes_per_sec));
    }
    if (!policy.ca_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_CAINFO, policy.ca_cert_pem.c_str());
    }
    if (!policy.client_cert_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLCERT, policy.client_cert_pem.c_str());
    }
    if (!policy.client_key_pem.empty()) {
        curl_easy_setopt(curl, CURLOPT_SSLKEY, policy.client_key_pem.c_str());
    }
    if (!policy.verify_tls_peer) {
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYPEER, 0L);
        curl_easy_setopt(curl, CURLOPT_SSL_VERIFYHOST, 0L);
    }
}

bool ProbeRemoteUpload(const std::string& url, const UploadPolicy& policy,
                       HeaderProbeState* state) {
    CURL* curl = curl_easy_init();
    if (curl == nullptr) return false;
    *state = HeaderProbeState{};
    curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
    curl_easy_setopt(curl, CURLOPT_NOBODY, 1L);
    curl_easy_setopt(curl, CURLOPT_HEADERFUNCTION, CaptureProbeHeaders);
    curl_easy_setopt(curl, CURLOPT_HEADERDATA, state);
    curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 15L);
    ApplyTlsAndThrottle(curl, policy);
    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_easy_cleanup(curl);
    return rc == CURLE_OK && (code == 200 || code == 404);
}

bool PatchFileResumableHttp(const std::string& src, const std::string& url,
                            const UploadPolicy& policy, uint64_t* bytes_copied,
                            int* resumed) {
    const std::string sha = HexSha256File(src);
    if (sha.empty()) return false;
    const uint64_t fsize = FileSizeOrZero(src);

    HeaderProbeState probe;
    if (!ProbeRemoteUpload(url, policy, &probe)) {
        return false;
    }
    if (probe.complete && !probe.sha256.empty() &&
        common::ConstantTimeEquals(probe.sha256, sha)) {
        if (resumed != nullptr) ++*resumed;
        return true;  // Already completely uploaded with matching SHA-256.
    }
    uint64_t offset = probe.complete ? 0ULL : std::min(probe.offset, fsize);
    std::ifstream in(src, std::ios::binary);
    if (!in) return false;
    if (offset > 0) {
        in.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
    }

    const uint64_t chunk_cap =
        std::max<uint64_t>(4096ULL, policy.resumable_chunk_bytes);
    std::vector<char> buf(static_cast<size_t>(std::min<uint64_t>(
        chunk_cap, std::max<uint64_t>(1ULL, fsize - offset))));

    do {
        const uint64_t remaining = fsize - offset;
        const size_t to_read =
            static_cast<size_t>(std::min<uint64_t>(remaining, chunk_cap));
        if (to_read > buf.size()) {
            buf.resize(to_read);
        }
        if (to_read > 0) {
            in.read(buf.data(), static_cast<std::streamsize>(to_read));
            if (static_cast<size_t>(in.gcount()) != to_read) {
                return false;
            }
        }
        const bool is_final = (offset + to_read >= fsize);

        CURL* curl = curl_easy_init();
        if (curl == nullptr) return false;
        struct curl_slist* hdrs = nullptr;
        const std::string off_hdr =
            "X-Upload-Offset: " + std::to_string(offset);
        const std::string tot_hdr =
            "X-Upload-Total-Length: " + std::to_string(fsize);
        const std::string cl_hdr =
            "Content-Length: " + std::to_string(to_read);
        hdrs = curl_slist_append(hdrs, off_hdr.c_str());
        hdrs = curl_slist_append(hdrs, tot_hdr.c_str());
        hdrs = curl_slist_append(hdrs, cl_hdr.c_str());
        hdrs = curl_slist_append(hdrs, "Expect:");
        std::string sha_hdr;
        if (is_final) {
            hdrs = curl_slist_append(hdrs, "X-Upload-Final: 1");
            sha_hdr = "X-Content-SHA256: " + sha;
            hdrs = curl_slist_append(hdrs, sha_hdr.c_str());
        }

        curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
        curl_easy_setopt(curl, CURLOPT_CUSTOMREQUEST, "PATCH");
        curl_easy_setopt(curl, CURLOPT_POSTFIELDS,
                         to_read > 0 ? buf.data() : "");
        curl_easy_setopt(curl, CURLOPT_POSTFIELDSIZE_LARGE,
                         static_cast<curl_off_t>(to_read));
        curl_easy_setopt(curl, CURLOPT_HTTPHEADER, hdrs);
        curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, DiscardWrite);
        curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 10L);
        curl_easy_setopt(curl, CURLOPT_TIMEOUT, 60L);
        ApplyTlsAndThrottle(curl, policy);

        const CURLcode rc = curl_easy_perform(curl);
        long code = 0;
        curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
        curl_slist_free_all(hdrs);
        curl_easy_cleanup(curl);

        if (rc != CURLE_OK || code < 200 || code >= 300) {
            return false;
        }
        offset += to_read;
        if (bytes_copied != nullptr) {
            *bytes_copied += to_read;
        }
    } while (offset < fsize);

    if (resumed != nullptr) ++*resumed;
    return true;
}

bool PutFileHttp(const std::string& src, const std::string& url,
                 const UploadPolicy& policy, uint64_t* bytes_copied,
                 int* resumed) {
    if (policy.resumable_chunk_bytes > 0) {
        return PatchFileResumableHttp(src, url, policy, bytes_copied, resumed);
    }
    const std::string sha = HexSha256File(src);
    if (sha.empty()) {
        return false;
    }
    const uint64_t fsize = FileSizeOrZero(src);
    FILE* fp = std::fopen(src.c_str(), "rb");
    if (fp == nullptr) {
        return false;
    }
    CURL* curl = curl_easy_init();
    if (curl == nullptr) {
        std::fclose(fp);
        return false;
    }
    struct curl_slist* hdrs = nullptr;
    const std::string sha_hdr = "X-Content-SHA256: " + sha;
    hdrs = curl_slist_append(hdrs, sha_hdr.c_str());
    hdrs = curl_slist_append(hdrs, "Expect:");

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
    ApplyTlsAndThrottle(curl, policy);

    const CURLcode rc = curl_easy_perform(curl);
    long code = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &code);
    curl_slist_free_all(hdrs);
    curl_easy_cleanup(curl);
    std::fclose(fp);

    if (rc != CURLE_OK || code < 200 || code >= 300) {
        return false;
    }
    if (bytes_copied != nullptr) {
        *bytes_copied += fsize;
    }
    return true;
}
#endif

void TransferIfExists(const std::string& src, const std::string& dest,
                      bool dest_is_http, const UploadPolicy& policy,
                      int* copied, int* resumed, int* failed,
                      uint64_t* bytes_copied) {
    if (!autolink::common::PathExists(src)) {
        return;
    }
    if (dest_is_http) {
#ifdef AUTOLOOP_WITH_CURL
        if (!PutFileHttp(src, dest, policy, bytes_copied, resumed)) {
            ++*failed;
            return;
        }
        ++*copied;
        return;
#else
        (void)policy;
        (void)resumed;
        ++*failed;
        return;
#endif
    }
    const std::string tmp = dest + ".tmp";
    if (!autolink::common::CopyFile(src, tmp)) {
        std::error_code ec;
        std::filesystem::remove(tmp, ec);
        ++*failed;
        return;
    }
    std::error_code ec;
    std::filesystem::rename(tmp, dest, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        ++*failed;
        return;
    }
    ++*copied;
    if (bytes_copied != nullptr) {
        *bytes_copied += FileSizeOrZero(dest);
    }
}

struct PendingEpisode {
    std::string stem;
    int priority_rank{3};
    std::string expected_sha256;
};

}  // namespace

bool UploadEpisodes(const std::string& src_dir, const std::string& dest_dir,
                    UploadReport* report) {
    return UploadEpisodesWithPolicy(src_dir, dest_dir, UploadPolicy{}, report);
}

bool UploadEpisodesWithPolicy(const std::string& src_dir,
                              const std::string& dest_dir,
                              const UploadPolicy& policy,
                              UploadReport* report) {
    UploadReport local;
    UploadReport* out = report != nullptr ? report : &local;
    *out = UploadReport{};
    if (src_dir.empty() || dest_dir.empty()) {
        out->reason = "empty path";
        return false;
    }
    if (!autolink::common::DirectoryExists(src_dir)) {
        out->reason = "source missing";
        return false;
    }
    const bool dest_is_http = IsHttpUrl(dest_dir);
    std::string dest_base = dest_dir;
    if (dest_is_http) {
        while (!dest_base.empty() && dest_base.back() == '/') {
            dest_base.pop_back();
        }
    } else if (!autolink::common::EnsureDirectory(dest_dir)) {
        out->reason = "dest create failed";
        return false;
    }

    constexpr char kSuffix[] = ".manifest.json";
    std::vector<PendingEpisode> queue;
    for (const auto& name :
         autolink::common::ListSubPaths(src_dir, DT_REG)) {
        if (name.size() < sizeof(kSuffix) - 1 ||
            name.compare(name.size() - (sizeof(kSuffix) - 1),
                         sizeof(kSuffix) - 1, kSuffix) != 0) {
            continue;
        }
        const std::string path = src_dir + "/" + name;
        std::string content;
        if (!autolink::common::GetContent(path, &content)) {
            ++out->failed;
            continue;
        }
        auto j = nlohmann::json::parse(content, nullptr, false);
        if (j.is_discarded()) {
            ++out->failed;
            continue;
        }
        if (!j.value("upload", false) || !j.value("admitted", false)) {
            ++out->skipped;
            continue;
        }
        std::string stem = j.value("episode_id", "");
        if (stem.empty()) {
            stem = name.substr(0, name.size() - (sizeof(kSuffix) - 1));
        }
        if (!IsSafeStem(stem)) {
            ++out->failed;
            continue;
        }
        queue.push_back(
            {stem,
             PriorityRank(j.value("priority", std::string("PRIORITY_P3"))),
             j.value("content_sha256", std::string{})});
    }

    std::stable_sort(queue.begin(), queue.end(),
                     [](const PendingEpisode& a, const PendingEpisode& b) {
                         return a.priority_rank < b.priority_rank;
                     });

    for (const auto& ep : queue) {
        const bool is_p0 = (ep.priority_rank == 0);
        const bool bypass = is_p0 && policy.p0_bypass_gate;
        if (!bypass) {
            if ((policy.require_wifi && !policy.wifi_connected) ||
                (policy.require_charging && !policy.charging)) {
                ++out->deferred;
                continue;
            }
            if (policy.max_bytes_budget > 0) {
                const uint64_t est_bytes =
                    (policy.metadata_only
                         ? 0ULL
                         : FileSizeOrZero(src_dir + "/" + ep.stem + ".mcap")) +
                    FileSizeOrZero(src_dir + "/" + ep.stem + ".sidecar.pb") +
                    FileSizeOrZero(src_dir + "/" + ep.stem + ".sidecar.json") +
                    FileSizeOrZero(src_dir + "/" + ep.stem + ".manifest.json");
                if (out->bytes_copied + est_bytes > policy.max_bytes_budget) {
                    ++out->deferred;
                    continue;
                }
            }
        }

        const int failed_before = out->failed;
        auto Transfer = [&](const std::string& suffix) {
            const std::string src_file = src_dir + "/" + ep.stem + suffix;
            const std::string dst_target =
                dest_is_http
                    ? (dest_base + "/" + ep.stem + "/" + ep.stem + suffix)
                    : (dest_dir + "/" + ep.stem + suffix);
            TransferIfExists(src_file, dst_target, dest_is_http, policy,
                             &out->copied, &out->resumed, &out->failed,
                             &out->bytes_copied);
        };
        if (!policy.metadata_only || bypass) {
            const std::string src_mcap = src_dir + "/" + ep.stem + ".mcap";
            if (!ep.expected_sha256.empty() &&
                autolink::common::PathExists(src_mcap) &&
                HexSha256File(src_mcap) != ep.expected_sha256) {
                ++out->failed;
                continue;  // Refuse to upload corrupted MCAP.
            }
            Transfer(".mcap");
        }
        Transfer(".sidecar.pb");
        Transfer(".sidecar.json");
        Transfer(".overlay.json");
        Transfer(".observations.jsonl");
        Transfer(".privacy.json");
        // Commit manifest last so downstream watchers observe complete episodes.
        if (out->failed == failed_before) {
            Transfer(".manifest.json");
        }
    }
    out->reason = out->failed == 0 ? "ok" : "copy_failed";
    return out->failed == 0;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
