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
 * @brief autoloop.convert CLI with autolink protobuf conf loading (cloud_convert.pb.txt).
 */

#include <cstdlib>
#include <iostream>
#include <string>
#include <vector>

#include "cloud/conversion/cli/check_command.hpp"
#include "cloud/conversion/cli/convert_command.hpp"
#include "common/base/conf_loader.hpp"
#include "common/proto/autoloop_conf.pb.h"

namespace {

void PrintUsage() {
    std::cerr << "usage: autoloop.convert convert [--conf=cloud_convert.pb.txt] "
                 "[<in_dir> <out_dir>]\n"
              << "       autoloop.convert check [--conf=cloud_convert.pb.txt] "
                 "[<in_dir>]\n";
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
    std::string conf_file = "cloud_convert.pb.txt";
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

    autoloop::common::CloudConvertOptions conf_proto;
    std::string resolved_conf;
    autoloop::cloud::ConvertOptions conv_opts;
    if (autoloop::common::LoadAutoloopConf(conf_file, &conf_proto,
                                           &resolved_conf)) {
        if (!conf_proto.reference_channel().empty()) {
            conv_opts.reference_channel = conf_proto.reference_channel();
        }
        if (conf_proto.max_skew_ns() > 0) {
            conv_opts.max_skew_ns = conf_proto.max_skew_ns();
        }
        if (conf_proto.fps() > 0.0) {
            conv_opts.fps = conf_proto.fps();
        }
        conv_opts.causal_only = conf_proto.causal_only();
    }

    autoloop::common::Status st;
    if (cmd == "convert") {
        std::string in_dir =
            positional.size() >= 1 ? positional[0] : EnvOrEmpty("AUTOLOOP_CONVERT_IN");
        std::string out_dir =
            positional.size() >= 2 ? positional[1] : EnvOrEmpty("AUTOLOOP_CONVERT_OUT");
        if (in_dir.empty()) in_dir = conf_proto.default_input_dir();
        if (out_dir.empty()) out_dir = conf_proto.default_output_dir();
        if (in_dir.empty() || out_dir.empty()) {
            std::cerr << "convert requires <in_dir> <out_dir> (or "
                         "AUTOLOOP_CONVERT_IN / AUTOLOOP_CONVERT_OUT)\n";
            return 2;
        }
        st = autoloop::cloud::RunConvert(in_dir, out_dir, conv_opts);
    } else if (cmd == "check") {
        std::string in_dir =
            positional.size() >= 1 ? positional[0] : EnvOrEmpty("AUTOLOOP_CONVERT_IN");
        if (in_dir.empty()) in_dir = conf_proto.default_input_dir();
        if (in_dir.empty()) {
            std::cerr << "check requires <in_dir> (or AUTOLOOP_CONVERT_IN)\n";
            return 2;
        }
        st = autoloop::cloud::RunCheck(in_dir);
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
