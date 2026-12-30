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
 * @file recorder_main.cpp
 * @brief CLI for autoloop.recorder: record, safety, replay, convert, pipeline, gate.
 */

#include <atomic>
#include <cstdlib>
#include <exception>
#include <string>
#include <thread>
#include <vector>

#include <CLI/CLI.hpp>
#include <glog/logging.h>

#include "nlohmann/json.hpp"

#include "autolink/autolink.hpp"
#include "autolink/common/file.hpp"
#include "autolink/state.hpp"
#include "autolink/time/rate.hpp"
#include "robot/recorder/convert.hpp"
#include "robot/recorder/observation.hpp"
#include "robot/recorder/pipeline.hpp"
#include "robot/recorder/hash_chain.hpp"
#include "robot/recorder/player.hpp"
#include "robot/recorder/recorder.hpp"
#include "robot/recorder/safety_monitor.hpp"
#include "robot/recorder/sidecar.hpp"
#include "robot/recorder/upload.hpp"
#include "robot/recorder/safety_latch.hpp"

namespace {

int RunRecord(const std::string& conf, bool full_dump) {
    if (!autolink::Init("autoloop.recorder")) {
        LOG(ERROR) << "autolink::Init failed";
        return EXIT_FAILURE;
    }
    auto opts = autoloop::robot::recorder::LoadRecorderOptions(conf);
    if (full_dump) {
        opts.set_full_dump(true);
    }
    autoloop::robot::recorder::Recorder recorder;
    if (!recorder.Configure(opts)) {
        LOG(ERROR) << "recorder configure failed";
        return EXIT_FAILURE;
    }
    auto node = autolink::CreateNode("recorder", "/autoloop/robot/recorder");
    if (!node || !recorder.Start(node)) {
        LOG(WARNING) << "recorder: autolink attach incomplete; spinning anyway";
    }
    const auto& ver = recorder.version();
    LOG(INFO) << "autoloop.recorder running admitted=" << ver.admitted
              << " git_sha=" << ver.tuple.git_sha()
              << " missing=" << ver.missing.size()
              << " full_dump=" << opts.full_dump()
              << " (bypass subscriber, does not join control)";
    std::atomic<bool> running{true};
    std::thread poller([&]() {
        autolink::Rate rate(10.0);
        while (running.load()) {
            recorder.SpinOnce();
            rate.Sleep();
        }
    });
    autolink::WaitForShutdown();
    running.store(false);
    if (poller.joinable()) {
        poller.join();
    }
    recorder.Shutdown();
    return EXIT_SUCCESS;
}

int RunReplay(const std::string& mcap, double rate, bool hil,
              const std::string& profile_name, bool sensors_only) {
    using autoloop::robot::recorder::ParseReplayProfile;
    using autoloop::robot::recorder::PlayMcap;
    using autoloop::robot::recorder::ReplayProfile;
    ReplayProfile profile = ParseReplayProfile(profile_name);
    if (hil) {
        const char* armed = std::getenv("HIL_ARMED");
        if (armed == nullptr || std::string(armed) != "1") {
            LOG(ERROR) << "HIL refused: set HIL_ARMED=1 after isolating robot "
                          "actuators";
            return EXIT_FAILURE;
        }
        autoloop::robot::recorder::SafetyLatch latch;
        if (latch.IsLatched()) {
            LOG(ERROR) << "HIL refused: SafetyLatch latched (" << latch.Reason()
                       << ")";
            return EXIT_FAILURE;
        }
        rate = 1.0;
        profile = ReplayProfile::kSensorIn;
        LOG(INFO) << "HIL: sensor_in republish at 1x (skips cmd_vel and mid-stack)";
    } else if (sensors_only) {
        profile = ReplayProfile::kMidStack;
    }
    if (!autolink::Init(hil ? "autoloop.recorder.hil"
                            : "autoloop.recorder.replay")) {
        LOG(ERROR) << "autolink::Init failed";
        return EXIT_FAILURE;
    }
    auto node =
        autolink::CreateNode("recorder_replay", "/autoloop/robot/recorder");
    const bool ok = PlayMcap(node, mcap, rate, profile);
    autolink::WaitForShutdown();
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

int RunGate(const std::string& records_dir) {
    const std::string path = records_dir + "/gate/latest.json";
    std::string content;
    if (!autolink::common::GetContent(path, &content)) {
        LOG(ERROR) << "gate snapshot missing: " << path;
        return EXIT_FAILURE;
    }
    nlohmann::json j;
    try {
        j = nlohmann::json::parse(content);
    } catch (const std::exception& e) {
        LOG(ERROR) << "gate snapshot unreadable: " << e.what();
        return EXIT_FAILURE;
    }
    const bool passed = j.value("publish_allowed", false);
    std::string reason;
    if (j.contains("gate") && j["gate"].is_object()) {
        reason = j["gate"].value("reason", "");
    }
    LOG(INFO) << "publish_allowed=" << passed
              << " episode=" << j.value("episode_id", "")
              << " reason=" << reason;
    return passed ? EXIT_SUCCESS : EXIT_FAILURE;
}

int RunSafety(const std::string& conf) {
    if (!autolink::Init("autoloop.recorder.safety")) {
        LOG(ERROR) << "autolink::Init failed";
        return EXIT_FAILURE;
    }
    auto opts = autoloop::robot::recorder::LoadRecorderOptions(conf);
    autoloop::robot::recorder::SafetyMonitor monitor;
    if (!monitor.Configure(opts)) {
        LOG(ERROR) << "safety monitor configure failed";
        return EXIT_FAILURE;
    }
    auto node = autolink::CreateNode("recorder_safety",
                                     "/autoloop/robot/recorder");
    if (!node || !monitor.Start(node)) {
        LOG(WARNING) << "safety_monitor: autolink attach incomplete";
    }
    LOG(INFO) << "autoloop.recorder safety running (latch-only, no cmd_vel "
                 "publish)";
    std::atomic<bool> running{true};
    std::thread poller([&]() {
        autolink::Rate rate(10.0);
        while (running.load()) {
            monitor.SpinOnce();
            rate.Sleep();
        }
    });
    autolink::WaitForShutdown();
    running.store(false);
    if (poller.joinable()) {
        poller.join();
    }
    monitor.Shutdown();
    return EXIT_SUCCESS;
}

int RunVerifyChain(const std::string& path) {
    autoloop::robot::recorder::SafetyHashChain chain;
    if (!chain.Load(path)) {
        LOG(ERROR) << "hash chain invalid or unreadable: " << path;
        return EXIT_FAILURE;
    }
    LOG(INFO) << "hash chain ok entries=" << chain.size()
              << " seal=" << chain.Seal();
    return EXIT_SUCCESS;
}

int RunUpload(const std::string& src, const std::string& dest,
              const autoloop::robot::recorder::UploadPolicy& policy) {
    autoloop::robot::recorder::UploadReport report;
    const bool ok = autoloop::robot::recorder::UploadEpisodesWithPolicy(
        src, dest, policy, &report);
    LOG(INFO) << "upload copied=" << report.copied
              << " resumed=" << report.resumed
              << " skipped=" << report.skipped
              << " deferred=" << report.deferred
              << " failed=" << report.failed
              << " bytes=" << report.bytes_copied << " " << report.reason;
    return ok ? EXIT_SUCCESS : EXIT_FAILURE;
}

int RunConvert(const std::string& mcap, const std::string& out, double fps) {
    if (!autoloop::robot::recorder::ConvertMcapToLeRobot(mcap, out, fps)) {
        LOG(ERROR) << "convert failed: " << mcap;
        return EXIT_FAILURE;
    }
    LOG(INFO) << "converted " << mcap << " -> " << out;
    return EXIT_SUCCESS;
}

int RunVerdict(const std::string& recorded, const std::string& replayed,
               const std::string& overlay, double match, bool factual) {
    const auto report = autoloop::robot::recorder::CompareMcaps(
        recorded, replayed, match, factual);
    if (!overlay.empty()) {
        autoloop::robot::recorder::WriteReplayOverlay(overlay, report);
    }
    LOG(INFO) << "verdict valid=" << report.valid()
              << " action_match=" << report.action_match()
              << " bit_exact=" << report.bit_exact()
              << " reason=" << report.reason();
    return report.valid() ? EXIT_SUCCESS : EXIT_FAILURE;
}

int RunObserve(const std::string& jsonl, const std::string& id,
               const std::string& desc, const std::vector<std::string>& nodes,
               const std::string& bt, int64_t t0, int64_t t1) {
    autoloop::robot::recorder::proto::Observation obs;
    obs.set_observation_id(id);
    obs.set_description(desc);
    obs.set_bt_node(bt);
    obs.set_start_monotonic_ns(t0);
    obs.set_end_monotonic_ns(t1);
    for (const auto& n : nodes) {
        obs.add_evidence_node_ids(n);
    }
    if (!autoloop::robot::recorder::AppendObservationJsonl(jsonl, obs)) {
        LOG(ERROR) << "observe rejected (need description + evidence_node_id)";
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}

int RunPipeline(const std::string& sidecar_path, double match,
                double coverage) {
    autoloop::robot::recorder::proto::EpisodeSidecar sidecar;
    if (!autolink::common::GetProtoFromBinaryFile(sidecar_path, &sidecar)) {
        LOG(ERROR) << "failed to read sidecar " << sidecar_path;
        return EXIT_FAILURE;
    }
    autoloop::robot::recorder::EpisodeBundle bundle;
    bundle.header = sidecar.header();
    for (const auto& n : sidecar.graph().nodes()) {
        if (n.bt_node().empty()) {
            continue;
        }
        const auto colon = n.label().rfind(':');
        const auto arrow =
            colon == std::string::npos ? std::string::npos
                                       : n.label().find("->", colon + 1);
        if (colon != std::string::npos && arrow != std::string::npos) {
            autoloop::robot::recorder::BtTransition t;
            t.node_name = n.bt_node();
            t.previous = n.label().substr(colon + 1, arrow - colon - 1);
            t.current = n.label().substr(arrow + 2);
            t.clock = n.clock();
            bundle.transitions.push_back(std::move(t));
        }
    }
    for (const auto& t : sidecar.triggers()) {
        bundle.triggers.push_back(t);
    }
    bundle.observations.assign(sidecar.observations().begin(),
                               sidecar.observations().end());
    bundle.safety_events.assign(sidecar.safety_events().begin(),
                                sidecar.safety_events().end());
    bundle.recorded_actions.assign(sidecar.recorded_actions().begin(),
                                   sidecar.recorded_actions().end());
    bundle.replayed_actions.assign(sidecar.replayed_actions().begin(),
                                   sidecar.replayed_actions().end());
    bundle.bit_exact = sidecar.replay().bit_exact();
    bundle.intervention_improved = sidecar.replay().intervention_improved();
    const auto out = autoloop::robot::recorder::RunEvidencePipeline(
        bundle, match, coverage);
    LOG(INFO) << "pipeline gate=" << out.gate().passed()
              << " reason=" << out.gate().reason();
    return out.gate().passed() ? EXIT_SUCCESS : EXIT_FAILURE;
}

}  // namespace

/**
 * @brief Process entry: default record; subcommands for replay / safety / offline tools.
 * @param [in] argc: Argument count.
 * @param [in] argv: Argument vector.
 * @return EXIT_SUCCESS on success.
 */
int main(int argc, char** argv) {
    std::string FLAGS_conf;
    CLI::App app{"autoloop.recorder"};
    app.require_subcommand(0, 1);
    app.add_option("--conf", FLAGS_conf, "RecorderOptions text proto");
    bool full_dump = false;
    app.add_flag("--full-dump", full_dump,
                 "Tester session: one episode, periodic MCAP flush, keep P2/P3");

    auto* replay = app.add_subcommand("replay", "SIL/HIL replay an episode MCAP");
    std::string replay_mcap;
    double replay_rate = 1.0;
    bool hil = false;
    bool sensors_only = false;
    std::string replay_profile = "open_loop";
    replay->add_option("-i,--mcap", replay_mcap,
                       "Input MCAP (or set AUTOLOOP_REPLAY_MCAP)");
    replay->add_option("-r,--rate", replay_rate,
                       "1=realtime, 0=as-fast-as-possible");
    replay->add_option("--profile", replay_profile,
                       "open_loop | mid_stack | sensor_in");
    replay->add_flag("--hil", hil,
                     "HIL: 1x sensor_in; refuse if SafetyLatch is set");
    replay->add_flag("--sensors-only", sensors_only,
                     "Alias of --profile mid_stack (live controller keeps /cmd_vel)");

    auto* safety =
        app.add_subcommand("safety", "L4 independent latch-only safety monitor");
    safety->add_option("--conf", FLAGS_conf, "RecorderOptions text proto");

    auto* upload = app.add_subcommand(
        "upload",
        "Upload admitted P0–P3 episodes (local dir or HTTP(S)/mTLS resumable)");
    std::string upload_src;
    std::string upload_dest;
    autoloop::robot::recorder::UploadPolicy upload_policy;
    upload->add_option("-s,--src", upload_src, "episodes/ directory")->required();
    upload->add_option("-d,--dest", upload_dest,
                       "destination dir or http(s)://host:port/episodes")
        ->required();
    upload->add_option("--chunk-bytes", upload_policy.resumable_chunk_bytes,
                       ">0 enables HEAD+PATCH resumable chunked HTTP upload");
    upload->add_option("--max-rate", upload_policy.max_bytes_per_sec,
                       "bandwidth throttle in bytes/sec (0 = unlimited)");
    upload->add_option("--budget", upload_policy.max_bytes_budget,
                       "per-run byte budget cap (0 = unlimited)");
    upload->add_option("--ca", upload_policy.ca_cert_pem,
                       "CA certificate PEM for HTTPS/mTLS");
    upload->add_option("--cert", upload_policy.client_cert_pem,
                       "client X.509 certificate PEM for mTLS");
    upload->add_option("--key", upload_policy.client_key_pem,
                       "client private key PEM for mTLS");
    upload->add_flag("--require-wifi", upload_policy.require_wifi,
                     "defer non-P0 uploads when off Wi-Fi");
    upload->add_flag("--require-charging", upload_policy.require_charging,
                     "defer non-P0 uploads until docked");
    upload->add_flag("--metadata-only", upload_policy.metadata_only,
                     "two-phase upload: ship sidecar/manifest first");

    auto* verify_chain =
        app.add_subcommand("verify-chain", "Verify L4 safety hash chain.bin");
    std::string chain_path;
    verify_chain->add_option("-i,--chain", chain_path, "safety/chain.bin")
        ->required();

    auto* convert =
        app.add_subcommand("convert", "MCAP → LeRobot v2.1 JSONL dataset");
    std::string convert_mcap;
    std::string convert_out;
    double fps = 10.0;
    convert->add_option("-i,--mcap", convert_mcap, "Input MCAP")->required();
    convert->add_option("-o,--out", convert_out, "Output dataset dir")
        ->required();
    convert->add_option("--fps", fps);

    auto* pipeline =
        app.add_subcommand("pipeline", "Re-run L2–L6 on a sidecar.pb");
    std::string sidecar_path;
    double match = 0.95;
    double coverage = 0.8;
    pipeline->add_option("-i,--sidecar", sidecar_path, "sidecar.pb")->required();
    pipeline->add_option("--match", match);
    pipeline->add_option("--coverage", coverage);

    auto* verdict =
        app.add_subcommand("verdict", "L6: compare recorded vs replayed MCAP");
    std::string rec_mcap;
    std::string rep_mcap;
    std::string overlay_path;
    double verdict_match = 0.95;
    bool interventional = false;
    verdict->add_option("-a,--recorded", rec_mcap, "Recorded MCAP")->required();
    verdict->add_option("-b,--replayed", rep_mcap, "Replayed MCAP")->required();
    verdict->add_option("-o,--overlay", overlay_path, "Write overlay JSON");
    verdict->add_option("--match", verdict_match);
    verdict->add_flag("--interventional", interventional,
                      "Intervention replay (default factual)");

    auto* gate = app.add_subcommand(
        "gate", "Exit 0 iff $records/gate/latest.json publish_allowed");
    std::string gate_dir;
    gate->add_option("-d,--dir", gate_dir, "records root")->required();

    auto* observe = app.add_subcommand(
        "observe", "Append observation jsonl bound to evidence nodes");
    std::string obs_path;
    std::string obs_id;
    std::string obs_desc;
    std::string obs_bt;
    std::vector<std::string> obs_nodes;
    int64_t obs_t0 = 0;
    int64_t obs_t1 = 0;
    observe->add_option("-o,--jsonl", obs_path, "observations.jsonl")
        ->required();
    observe->add_option("--id", obs_id, "observation_id")->required();
    observe->add_option("-d,--desc", obs_desc, "description")->required();
    observe->add_option("-n,--node", obs_nodes, "evidence_node_id")->required();
    observe->add_option("--bt", obs_bt);
    observe->add_option("--from", obs_t0);
    observe->add_option("--to", obs_t1);

    try {
        app.parse(argc, argv);
    } catch (const CLI::ParseError& e) {
        return app.exit(e);
    }

    const std::string conf =
        FLAGS_conf.empty() ? std::string("recorder.pb.txt") : FLAGS_conf;
    if (replay->parsed()) {
        if (replay_mcap.empty()) {
            if (const char* env = std::getenv("AUTOLOOP_REPLAY_MCAP");
                env != nullptr && env[0] != '\0') {
                replay_mcap = env;
            }
        }
        if (replay_mcap.empty()) {
            LOG(ERROR) << "replay requires --mcap or AUTOLOOP_REPLAY_MCAP";
            return EXIT_FAILURE;
        }
        return RunReplay(replay_mcap, replay_rate, hil, replay_profile,
                         sensors_only);
    }
    if (gate->parsed()) {
        return RunGate(gate_dir);
    }
    if (safety->parsed()) {
        return RunSafety(conf);
    }
    if (upload->parsed()) {
        return RunUpload(upload_src, upload_dest, upload_policy);
    }
    if (verify_chain->parsed()) {
        return RunVerifyChain(chain_path);
    }
    if (convert->parsed()) {
        return RunConvert(convert_mcap, convert_out, fps);
    }
    if (pipeline->parsed()) {
        return RunPipeline(sidecar_path, match, coverage);
    }
    if (verdict->parsed()) {
        return RunVerdict(rec_mcap, rep_mcap, overlay_path, verdict_match,
                          !interventional);
    }
    if (observe->parsed()) {
        return RunObserve(obs_path, obs_id, obs_desc, obs_nodes, obs_bt, obs_t0,
                          obs_t1);
    }
    return RunRecord(conf, full_dump);
}
