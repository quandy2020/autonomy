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
 * @file main.cpp
 * @brief autoloop.convert CLI: convert, check, ingest, and serve (cloud L2-L5 daemon).
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

#include "cloud/conversion/cli/check_command.hpp"
#include "cloud/conversion/cli/convert_command.hpp"
#include "cloud/pipeline_service.hpp"
#include "common/base/conf_loader.hpp"
#include "common/proto/autoloop_conf.pb.h"

namespace {

std::atomic<bool> g_stop_requested{false};

void HandleSignal(int) { g_stop_requested.store(true, std::memory_order_release); }

void PrintUsage() {
    std::cerr
        << "usage: autoloop.convert convert [--conf=cloud_convert.pb.txt] "
           "[<in_dir> <out_dir>]\n"
        << "       autoloop.convert check   [--conf=cloud_convert.pb.txt] "
           "[<in_dir>]\n"
        << "       autoloop.convert ingest  [--conf=cloud_pipeline.pb.txt] "
           "<episode_dir>\n"
        << "       autoloop.convert serve   [--conf=cloud_pipeline.pb.txt]\n";
}

std::string EnvOrEmpty(const char* key) {
    const char* v = std::getenv(key);
    return (v != nullptr) ? std::string(v) : std::string{};
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        PrintUsage();
        return 2;
    }

    std::string cmd;
    std::string conf_file;
    std::vector<std::string> positional;
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            PrintUsage();
            return 0;
        }
        if (arg.rfind("--conf=", 0) == 0) {
            conf_file = arg.substr(7);
        } else if (arg == "--conf" && i + 1 < argc) {
            conf_file = argv[++i];
        } else if (cmd.empty()) {
            cmd = arg;
        } else {
            positional.push_back(std::move(arg));
        }
    }

    autoloop::common::CloudConvertOptions conv_proto;
    autoloop::cloud::ConvertOptions conv_opts;
    const std::string conv_conf =
        (cmd == "convert" || cmd == "check") && !conf_file.empty()
            ? conf_file
            : std::string("cloud_convert.pb.txt");
    if (autoloop::common::LoadAutoloopConf(conv_conf, &conv_proto)) {
        if (!conv_proto.reference_channel().empty()) {
            conv_opts.reference_channel = conv_proto.reference_channel();
        }
        if (conv_proto.max_skew_ns() > 0) {
            conv_opts.max_skew_ns = conv_proto.max_skew_ns();
        }
        if (conv_proto.fps() > 0.0) {
            conv_opts.fps = conv_proto.fps();
        }
        conv_opts.causal_only = conv_proto.causal_only();
        conv_opts.encode_mp4 = conv_proto.encode_mp4();
        conv_opts.require_privacy_attestation =
            conv_proto.require_privacy_attestation();
        conv_opts.require_plate_blur = conv_proto.require_plate_blur();
    }

    autoloop::common::Status st;
    if (cmd == "convert") {
        std::string in_dir = positional.size() >= 1
                                 ? positional[0]
                                 : EnvOrEmpty("AUTOLOOP_CONVERT_IN");
        std::string out_dir = positional.size() >= 2
                                  ? positional[1]
                                  : EnvOrEmpty("AUTOLOOP_CONVERT_OUT");
        if (in_dir.empty()) in_dir = conv_proto.default_input_dir();
        if (out_dir.empty()) out_dir = conv_proto.default_output_dir();
        if (in_dir.empty() || out_dir.empty()) {
            std::cerr << "convert requires <in_dir> <out_dir> (or "
                         "AUTOLOOP_CONVERT_IN / AUTOLOOP_CONVERT_OUT)\n";
            return 2;
        }
        st = autoloop::cloud::RunConvert(in_dir, out_dir, conv_opts);
    } else if (cmd == "check") {
        std::string in_dir = positional.size() >= 1
                                 ? positional[0]
                                 : EnvOrEmpty("AUTOLOOP_CONVERT_IN");
        if (in_dir.empty()) in_dir = conv_proto.default_input_dir();
        if (in_dir.empty()) {
            std::cerr << "check requires <in_dir> (or AUTOLOOP_CONVERT_IN)\n";
            return 2;
        }
        st = autoloop::cloud::RunCheck(in_dir);
    } else if (cmd == "ingest" || cmd == "serve") {
        autoloop::common::CloudPipelineOptions pipe_proto;
        const std::string pipe_conf =
            conf_file.empty() ? std::string("cloud_pipeline.pb.txt") : conf_file;
        (void)autoloop::common::LoadAutoloopConf(pipe_conf, &pipe_proto);

        autoloop::cloud::CloudPipelineService svc;
        st = svc.Init(pipe_proto, conv_opts);
        if (!st.ok()) {
            std::cerr << st.message() << "\n";
            return 1;
        }
        if (cmd == "ingest") {
            if (positional.empty()) {
                std::cerr << "ingest requires <episode_dir>\n";
                return 2;
            }
            st = svc.ProcessEpisode(positional[0]);
        } else {
            std::signal(SIGINT, HandleSignal);
            std::signal(SIGTERM, HandleSignal);
            const bool use_tls = !pipe_proto.tls_cert_pem().empty() &&
                                 !pipe_proto.tls_key_pem().empty();
            st = use_tls ? svc.StartTls(pipe_proto.tls_cert_pem(),
                                        pipe_proto.tls_key_pem(),
                                        pipe_proto.client_ca_pem())
                         : svc.Start();
            if (!st.ok()) {
                std::cerr << st.message() << "\n";
                return 1;
            }
            const char* scheme = use_tls ? "https" : "http";
            std::cout << "autoloop.cloud serving " << scheme << "://"
                      << pipe_proto.http_bind_host() << ":" << svc.bound_port()
                      << " (mtls=" << (svc.mtls_enabled() ? "on" : "off")
                      << " workers=" << svc.conversion_workers()
                      << ") review=" << scheme << "://"
                      << pipe_proto.http_bind_host() << ":" << svc.bound_port()
                      << "/review metrics=/metrics ingest="
                      << pipe_proto.ingest_dir()
                      << " publish=" << pipe_proto.publish_root() << std::endl;
            while (!g_stop_requested.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            svc.Stop();
            const auto stats = svc.stats();
            std::cout << "autoloop.cloud stopped ingested=" << stats.ingested_ok
                      << " duplicates=" << stats.duplicates_skipped
                      << " rejected=" << stats.rejected << std::endl;
            return 0;
        }
    } else {
        PrintUsage();
        return 2;
    }

    if (!st.ok()) {
        std::cerr << st.message() << "\n";
        return 1;
    }
    return 0;
}
