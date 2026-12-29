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
 * @file recorder.cpp
 * @brief Bypass recorder: flag-gated parse, TakeAll flush, MCAP + sidecar.
 */

#include "robot/recorder/recorder.hpp"

#include <cstddef>
#include <fstream>
#include <optional>
#include <sstream>
#include <unordered_map>

#include "autolink/common/environment.hpp"
#include "autolink/common/file.hpp"
#include "autolink/common/log.hpp"
#include "automsgs/msgs/nav_msgs/behavior_tree.pb.h"
#include "automsgs/msgs/vehicle_msgs/robot_task_status.pb.h"
#include "robot/recorder/clock.hpp"
#include "robot/recorder/disk_guard.hpp"
#include "robot/recorder/hash_chain.hpp"
#include "robot/recorder/metrics.hpp"
#include "robot/recorder/pipeline.hpp"
#include "robot/recorder/sidecar.hpp"
#include "robot/recorder/signals.hpp"
#include "robot/recorder/value_tier.hpp"

namespace autoloop {
namespace robot {
namespace recorder {

namespace {

void ApplyDefaults(proto::RecorderOptions* opts) {
    if (opts->buffer_sec() <= 0) {
        opts->set_buffer_sec(30.0);
    }
    if (opts->bt_log_channel().empty()) {
        opts->set_bt_log_channel("/behavior_tree/log");
    }
    if (opts->cmd_vel_channel().empty()) {
        opts->set_cmd_vel_channel("/cmd_vel");
    }
    if (opts->shadow_cmd_vel_channel().empty()) {
        opts->set_shadow_cmd_vel_channel("/navigation/cmd_vel_candidate");
    }
    if (opts->odom_channel().empty()) {
        opts->set_odom_channel("/odom");
    }
    if (opts->plan_channel().empty()) {
        opts->set_plan_channel("/plan");
    }
    if (opts->teleop_goal_channel().empty()) {
        opts->set_teleop_goal_channel("/autonomy/task/teleop/goal");
    }
    if (opts->p2_sample_rate() <= 0) {
        opts->set_p2_sample_rate(0.5);
    }
    if (opts->p3_sample_rate() <= 0) {
        opts->set_p3_sample_rate(0.1);
    }
    if (opts->max_cmd_vx() <= 0) {
        opts->set_max_cmd_vx(2.0);
    }
    if (opts->max_cmd_wz() <= 0) {
        opts->set_max_cmd_wz(2.0);
    }
    if (opts->action_match_threshold() <= 0) {
        opts->set_action_match_threshold(0.95);
    }
    if (opts->attribution_coverage_floor() <= 0) {
        opts->set_attribution_coverage_floor(0.8);
    }
    if (opts->channels_size() == 0) {
        for (const char* name :
             {"/odom", "/tf", "/tf_static", "/scan", "/imu", "/map",
              "/camera/image_raw", "/cmd_vel", "/navigation/cmd_vel_candidate",
              "/plan", "/behavior_tree/log", "/perception/lidar_bev",
              "/perception/policy_raw", "/perception/follow/grid",
              "/global_costmap", "/atlas/occupancy_grid",
              "/autonomy/task/navigation/goal",
              "/autonomy/task/navigation/feedback",
              "/autonomy/task/teleop/goal", "/autonomy/task/teleop/feedback",
              "/autonomy/task/localization/goal",
              "/autonomy/task/localization/feedback",
              "/autonomy/task/mapping/goal", "/autonomy/task/mapping/feedback",
              "/autonomy/task/charging/goal",
              "/autonomy/task/charging/feedback",
              "/autonomy/task/tracking/goal",
              "/autonomy/task/tracking/feedback",
              "/autonomy/task/exploration/goal",
              "/autonomy/task/exploration/feedback",
              "/autonomy/task/voice/goal",
              "/autonomy/task/voice/feedback", "/goal_pose"}) {
            opts->add_channels()->set_name(name);
        }
    }
    if (opts->flush_period_sec() <= 0) {
        opts->set_flush_period_sec(1.0);
    }
    if (opts->post_trigger_sec() <= 0) {
        opts->set_post_trigger_sec(5.0);
    }
    if (opts->localization_quality_floor() <= 0) {
        opts->set_localization_quality_floor(0.3);
    }
    if (opts->output_dir().empty()) {
        opts->set_output_dir(DefaultRecordRoot());
    }
}

std::optional<EpisodeState> MaybeParseBt(
    const Sample& sample, const std::string& bt_channel,
    EpisodeTracker* episodes, TriggerEngine* triggers,
    std::vector<proto::TriggerEvent>* pending) {
    if (sample.channel != bt_channel) {
        return std::nullopt;
    }
    automsgs::msgs::nav_msgs::BehaviorTreeLog log;
    if (!log.ParseFromArray(sample.payload.data(),
                            static_cast<int>(sample.payload.size()))) {
        return std::nullopt;
    }
    std::optional<EpisodeState> closed;
    for (const auto& ev : log.event_log()) {
        BtTransition t;
        t.node_name = ev.node_name();
        t.previous = ev.previous_status();
        t.current = ev.current_status();
        t.clock = sample.clock;
        if (auto done = episodes->OnBtStatus(t)) {
            closed = std::move(done);
        }
        if (auto trg = triggers->OnBtStatus(t.node_name, t.previous, t.current,
                                            t.clock)) {
            pending->push_back(*trg);
        }
    }
    return closed;
}

}  // namespace

std::string DefaultRecordRoot() {
    const std::string root = autolink::common::GetEnv("AUTOLOOP_RECORD_ROOT");
    if (!root.empty()) {
        return root;
    }
    const std::string home = autolink::common::GetEnv("HOME");
    if (!home.empty()) {
        return home + "/.autoloop/records";
    }
    return "/tmp/autoloop/records";
}

proto::RecorderOptions LoadRecorderOptions(const std::string& conf_file) {
    proto::RecorderOptions options;
    const std::string file =
        conf_file.empty() ? std::string("recorder.pb.txt") : conf_file;
    if (autolink::common::PathIsAbsolute(file) ||
        file.find('/') != std::string::npos) {
        std::string path;
        if (autolink::common::GetFilePathWithEnv(file, "AUTOLOOP_CONF_PATH",
                                                 &path) ||
            autolink::common::GetFilePathWithEnv(file, "AUTONOMY_CONF_PATH",
                                                 &path) ||
            autolink::common::PathExists(file)) {
            if (path.empty()) {
                path = file;
            }
            if (!autolink::common::GetProtoFromFile(path, &options)) {
                AWARN << "recorder: failed to load " << path;
            }
            ApplyDefaults(&options);
            return options;
        }
    }
    if (autolink::common::PathExists(file) &&
        autolink::common::GetProtoFromFile(file, &options)) {
        ApplyDefaults(&options);
        return options;
    }
    AWARN << "recorder: using defaults, failed to load " << file;
    ApplyDefaults(&options);
    return options;
}

Recorder::~Recorder() { Shutdown(); }

bool Recorder::Configure(const proto::RecorderOptions& options) {
    options_ = options;
    ApplyDefaults(&options_);
    version_ = MakeVersionTuple(options_);
    time_source_ = options_.time_source() == proto::TIME_SOURCE_UNSPECIFIED
                       ? proto::TIME_SOURCE_SOFTWARE
                       : options_.time_source();
    const int64_t window_ns =
        static_cast<int64_t>(options_.buffer_sec() * 1e9);
    buffer_ = std::make_unique<RollingBuffer>(
        window_ns, static_cast<size_t>(options_.buffer_max_bytes()));
    triggers_ = std::make_unique<TriggerEngine>(options_);
    chain_ = SafetyHashChain(options_.robot_id());
    const std::string chain_path =
        options_.output_dir() + "/safety/chain.bin";
    if (autolink::common::PathExists(chain_path)) {
        chain_.Load(chain_path);
    }
    return true;
}

bool Recorder::Start(const std::shared_ptr<autolink::Node>& node) {
    if (!buffer_ || !triggers_) {
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(flush_mu_);
        EnsureFlushWorkerStartedLocked();
    }
    if (options_.full_dump()) {
        std::lock_guard<std::mutex> lock(mutex_);
        episodes_.SetSessionMode(true);
        episodes_.OnGoal(NowDualClock(time_source_));
        AINFO << "recorder: full_dump session " << episodes_.state().episode_id
              << " flush_period=" << options_.flush_period_sec() << "s";
    }
    return subscriber_.Attach(
        node, options_, [this](Sample sample) { HandleSample(std::move(sample)); });
}

void Recorder::HandleSample(Sample sample) {
    std::lock_guard<std::mutex> lock(mutex_);
    const size_t n_triggers = pending_triggers_.size();
    const uint16_t flags = sample.flags != 0
                               ? sample.flags
                               : SampleFlagsFor(sample.channel, options_);
    if (flags & kSampleGoal) {
        episodes_.OnGoal(sample.clock);
    }
    std::optional<EpisodeState> closed;
    if (flags & kSampleBt) {
        closed = MaybeParseBt(sample, options_.bt_log_channel(), &episodes_,
                              triggers_.get(), &pending_triggers_);
    }
    if (auto trg = triggers_->OnSample(sample)) {
        pending_triggers_.push_back(*trg);
    }

    if (flags & kSampleOdom) {
        if (auto pose = ParseOdom(sample)) {
            path_tracker_.SetOdom(*pose);
            if (auto d = path_tracker_.Deviation()) {
                if (auto trg = triggers_->OnPathDeviation(*d, sample.clock)) {
                    pending_triggers_.push_back(*trg);
                }
            }
        }
    }
    if (flags & kSamplePlan) {
        if (auto path = ParsePath(sample)) {
            path_tracker_.SetPath(*path);
        }
    }
    if (flags & kSampleCost) {
        if (auto c = ParseCost(sample)) {
            if (auto trg = triggers_->OnCost(*c, sample.clock)) {
                pending_triggers_.push_back(*trg);
            }
        }
    }
    if (flags & kSampleCmdVel) {
        if (auto tw = ParseTwist(sample)) {
            last_prod_vx_ = tw->linear().x();
            last_prod_wz_ = tw->angular().z();
            last_prod_cmd_ns_ = sample.clock.monotonic_ns();
            actions_.push_back(TwistToAction(
                *tw, static_cast<uint32_t>(actions_.size()),
                sample.clock.monotonic_ns()));
            constexpr size_t kMaxActions = 8192;
            if (actions_.size() > kMaxActions) {
                actions_.erase(actions_.begin(),
                               actions_.begin() + static_cast<std::ptrdiff_t>(
                                                      kMaxActions / 2));
            }
        }
    }
    if (sample.channel == options_.shadow_cmd_vel_channel() &&
        last_prod_cmd_ns_ > 0 &&
        (sample.clock.monotonic_ns() - last_prod_cmd_ns_) <= 500'000'000) {
        if (auto cand = ParseTwist(sample)) {
            if (auto trg = triggers_->OnShadowComparison(
                    last_prod_vx_, last_prod_wz_, cand->linear().x(),
                    cand->angular().z(), sample.clock)) {
                pending_triggers_.push_back(*trg);
            }
        }
    }
    if ((flags & kSampleTeleop) && episodes_.state().open) {
        if (auto trg = triggers_->OnTakeover(sample.clock, sample.channel)) {
            pending_triggers_.push_back(*trg);
        }
    }
    if (flags & kSampleFeedback) {
        if (auto result = ParseTaskResult(sample)) {
            using automsgs::msgs::vehicle_msgs::ROBOT_TASK_STATUS_CANCELED;
            using automsgs::msgs::vehicle_msgs::ROBOT_TASK_STATUS_FAILED;
            if (result->status() == ROBOT_TASK_STATUS_FAILED ||
                result->status() == ROBOT_TASK_STATUS_CANCELED) {
                if (auto trg = triggers_->OnTaskFailure(
                        sample.clock, result->message(), sample.channel)) {
                    pending_triggers_.push_back(*trg);
                }
                if (!options_.full_dump() && episodes_.state().open) {
                    closed = episodes_.Close(sample.clock, result->message());
                }
            }
        }
        if (auto q = ParseLocalizationQuality(sample)) {
            if (auto trg = triggers_->OnLocalizationQuality(
                    static_cast<double>(*q), sample.clock)) {
                pending_triggers_.push_back(*trg);
            }
        }
    }

    buffer_->Push(std::move(sample));
    if (closed) {
        FlushLocked(closed->episode_id, true, &*closed);
        return;
    }
    if (pending_triggers_.size() > n_triggers) {
        HandleTrigger(pending_triggers_.back());
    }
}

void Recorder::HandleTrigger(const proto::TriggerEvent& event) {
    if (!episodes_.state().open) {
        episodes_.OnGoal(event.clock());
    }
    if (!options_.full_dump()) {
        const int64_t post_ns =
            static_cast<int64_t>(options_.post_trigger_sec() * 1e9);
        post_trigger_deadline_ns_ = event.clock().monotonic_ns() + post_ns;
    }
    FlushLocked(episodes_.state().episode_id, false, nullptr);
}

void Recorder::SpinOnce() {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = NowDualClock(time_source_);
    if (triggers_) {
        for (auto& trg : triggers_->PollTimeouts(now)) {
            pending_triggers_.push_back(trg);
            HandleTrigger(trg);
        }
    }
    if (auto trg = triggers_->OnSafetyLatch(latch_.IsLatched(), latch_.Reason(),
                                            now)) {
        pending_triggers_.push_back(*trg);
        HandleTrigger(*trg);
    }
    if (!options_.full_dump() && episodes_.state().open &&
        post_trigger_deadline_ns_ > 0 &&
        now.monotonic_ns() >= post_trigger_deadline_ns_) {
        post_trigger_deadline_ns_ = 0;
        auto closed = episodes_.Close(now, "post_trigger_window");
        if (closed) {
            FlushLocked(closed->episode_id, true, &*closed);
        }
        return;
    }
    if (options_.full_dump() && episodes_.state().open) {
        const int64_t period_ns = static_cast<int64_t>(
            options_.flush_period_sec() * 1e9);
        if (last_periodic_flush_ns_ == 0 ||
            now.monotonic_ns() - last_periodic_flush_ns_ >= period_ns) {
            FlushLocked(episodes_.state().episode_id, false, nullptr);
            last_periodic_flush_ns_ = now.monotonic_ns();
        }
    }
}

proto::EpisodeHeader Recorder::MakeHeaderLocked(
    const std::string& episode_id, const EpisodeState* closed) const {
    proto::EpisodeHeader header;
    header.set_episode_id(episode_id);
    *header.mutable_version() = version_.tuple;
    header.set_admitted(version_.admitted || !options_.require_version_tuple());
    for (const auto& m : version_.missing) {
        header.add_missing_fields(m);
    }
    header.set_robot_id(options_.robot_id());
    header.set_time_source(time_source_);
    const auto& st = closed != nullptr ? *closed : episodes_.state();
    header.set_bt_root(st.bt_root);
    *header.mutable_start() = st.start;
    if (closed != nullptr && closed->end.monotonic_ns() > 0) {
        *header.mutable_end() = closed->end;
    } else {
        *header.mutable_end() = NowDualClock(time_source_);
    }
    const bool task_success =
        closed != nullptr && closed->close_reason == "SUCCESS";
    header.set_priority(triggers_->Classify(pending_triggers_, task_success));
    if (options_.require_version_tuple() && !version_.admitted) {
        header.set_admitted(false);
    }
    return header;
}

std::string Recorder::OutputDir(bool admitted) const {
    return options_.output_dir() + (admitted ? "/episodes" : "/diagnostics");
}

void Recorder::EnsureFlushWorkerStartedLocked() {
    if (!flush_thread_.joinable()) {
        flush_stop_ = false;
        flush_thread_ = std::thread(&Recorder::FlushWorkerLoop, this);
    }
}

void Recorder::StopFlushWorker() {
    std::thread worker;
    {
        std::lock_guard<std::mutex> lock(flush_mu_);
        flush_stop_ = true;
        flush_cv_.notify_all();
        worker = std::move(flush_thread_);
    }
    if (worker.joinable()) {
        worker.join();
    }
}

void Recorder::DrainPendingFlushes() {
    std::unique_lock<std::mutex> lock(flush_mu_);
    flush_done_cv_.wait(lock, [this]() {
        return flush_queue_.empty() && !flush_active_;
    });
}

void Recorder::FlushWorkerLoop() {
    while (true) {
        FlushJob job;
        {
            std::unique_lock<std::mutex> lock(flush_mu_);
            flush_cv_.wait(lock, [this]() {
                return flush_stop_ || !flush_queue_.empty();
            });
            if (flush_queue_.empty()) {
                if (flush_stop_) {
                    break;
                }
                continue;
            }
            job = std::move(flush_queue_.front());
            flush_queue_.pop_front();
            flush_active_ = true;
        }
        ExecuteFlushJob(std::move(job));
        {
            std::lock_guard<std::mutex> lock(flush_mu_);
            flush_active_ = false;
            if (flush_queue_.empty()) {
                flush_done_cv_.notify_all();
            }
        }
    }
    if (writer_.is_open()) {
        writer_.Close();
    }
}

void Recorder::FlushLocked(const std::string& episode_id, bool close_episode,
                           const EpisodeState* closed) {
    if (buffer_ == nullptr || episode_id.empty()) {
        return;
    }
    FlushJob job;
    job.episode_id = episode_id;
    job.header = MakeHeaderLocked(episode_id, closed);
    job.batch = buffer_->TakeAll();
    if (!job.batch.empty()) {
        last_flushed_ns_ = job.batch.back().clock.monotonic_ns();
    }
    job.close_episode = close_episode;
    if (close_episode) {
        job.transitions = closed != nullptr ? closed->transitions
                                            : episodes_.state().transitions;
        job.triggers = std::move(pending_triggers_);
        job.observations = std::move(observations_);
        job.actions = std::move(actions_);
        pending_triggers_.clear();
        observations_.clear();
        actions_.clear();
        pending_safety_.clear();
        last_flushed_ns_ = 0;
        last_periodic_flush_ns_ = 0;
        post_trigger_deadline_ns_ = 0;
    }

    std::lock_guard<std::mutex> fl(flush_mu_);
    EnsureFlushWorkerStartedLocked();
    constexpr size_t kMaxFlushQueue = 16;
    if (flush_queue_.size() >= kMaxFlushQueue) {
        bool evicted = false;
        for (auto it = flush_queue_.begin(); it != flush_queue_.end(); ++it) {
            if (!it->close_episode &&
                it->header.priority() != proto::PRIORITY_P0) {
                flush_queue_.erase(it);
                ++dropped_flush_jobs_;
                evicted = true;
                break;
            }
        }
        if (!evicted && !close_episode) {
            ++dropped_flush_jobs_;
            return;
        }
    }
    flush_queue_.push_back(std::move(job));
    flush_cv_.notify_one();
}

void Recorder::ExecuteFlushJob(FlushJob&& job) {
    const std::string dir = OutputDir(job.header.admitted());
    autolink::common::EnsureDirectory(dir);
    const auto disk = EnsureDiskHeadroom(dir);
    if (!disk.write_allowed) {
        AWARN << "recorder: disk circuit breaker tripped, free_bytes="
              << disk.available_bytes << " dropping flush for "
              << job.episode_id;
        if (job.close_episode) {
            if (writer_.is_open()) {
                writer_.Close();
            }
            ++disk_dropped_episodes_;
        }
        return;
    }
    const std::string mcap_path = dir + "/" + job.episode_id + ".mcap";
    if (!writer_.is_open()) {
        if (!writer_.Open(mcap_path, job.header, options_.compress_mcap())) {
            AWARN << "recorder: failed to open " << mcap_path;
            return;
        }
    }
    for (const auto& sample : job.batch) {
        if (!writer_.WriteSample(sample)) {
            AWARN << "recorder: write error on " << mcap_path;
            break;
        }
    }
    {
        std::lock_guard<std::mutex> fl(flush_mu_);
        last_path_ = writer_.path();
    }
    if (!job.close_episode) {
        writer_.Flush();
        return;
    }

    const auto obs_path = dir + "/" + job.episode_id + ".observations.jsonl";
    auto loaded = LoadObservationsJsonl(obs_path);
    job.observations.insert(job.observations.end(), loaded.begin(),
                            loaded.end());

    std::vector<proto::SafetyEvent> safety_events;
    for (const auto& trg : job.triggers) {
        if (trg.kind() != proto::TRIGGER_ESTOP &&
            trg.kind() != proto::TRIGGER_TASK_FAILURE) {
            continue;
        }
        proto::SafetyEvent ev;
        ev.set_event_id(trg.evidence_node_id());
        ev.set_kind(proto::TriggerKind_Name(trg.kind()));
        ev.set_episode_id(job.episode_id);
        *ev.mutable_clock() = trg.clock();
        *ev.mutable_version() = job.header.version();
        ev.set_bt_node(job.header.bt_root());
        safety_events.push_back(chain_.Append(ev));
    }

    EpisodeBundle bundle;
    bundle.header = job.header;
    bundle.transitions = std::move(job.transitions);
    bundle.triggers = std::move(job.triggers);
    bundle.observations = std::move(job.observations);
    bundle.recorded_actions = std::move(job.actions);
    bundle.bit_exact = false;
    bundle.safety_events = std::move(safety_events);
    const std::string metrics_dir = options_.output_dir() + "/metrics";
    autolink::common::EnsureDirectory(metrics_dir);
    const std::string metrics_path = metrics_dir + "/episodes.jsonl";
    bundle.history = LoadEpisodeMetrics(metrics_path);
    const auto sidecar = RunEvidencePipeline(
        bundle, options_.action_match_threshold(),
        options_.attribution_coverage_floor());
    writer_.Close();

    std::string content_sha256;
    {
        std::ifstream in(mcap_path, std::ios::binary);
        if (in) {
            std::ostringstream ss;
            ss << in.rdbuf();
            const std::string raw = Sha256(ss.str());
            static const char* kHex = "0123456789abcdef";
            content_sha256.resize(raw.size() * 2);
            for (size_t i = 0; i < raw.size(); ++i) {
                const auto b = static_cast<unsigned char>(raw[i]);
                content_sha256[i * 2] = kHex[b >> 4];
                content_sha256[i * 2 + 1] = kHex[b & 0xf];
            }
        }
    }

    const auto upload = DecideUpload(
        job.header.priority(), job.episode_id, job.header.bt_root(),
        options_.full_dump() ? 1.0 : options_.p2_sample_rate(),
        options_.full_dump() ? 1.0 : options_.p3_sample_rate());
    autolink::common::SetProtoToBinaryFile(
        sidecar, dir + "/" + job.episode_id + ".sidecar.pb");
    WriteSidecarJson(dir + "/" + job.episode_id + ".sidecar.json", sidecar);
    WriteManifest(dir + "/" + job.episode_id + ".manifest.json", job.header,
                  upload, content_sha256);
    WriteReplayOverlay(dir + "/" + job.episode_id + ".overlay.json",
                       sidecar.replay());
    AppendEpisodeMetric(metrics_path, MetricFromSidecar(sidecar));
    const std::string gate_dir = options_.output_dir() + "/gate";
    autolink::common::EnsureDirectory(gate_dir);
    auto fleet = bundle.history;
    fleet.push_back(MetricFromSidecar(sidecar));
    WriteGateSnapshot(gate_dir + "/latest.json", sidecar.gate(),
                      ComputeMetrics(fleet), job.episode_id);
    if (job.header.priority() == proto::PRIORITY_P0) {
        const std::string log_root = autolink::common::GetEnv("AUTOLOOP_LOG_ROOT");
        if (!log_root.empty()) {
            WriteHazardPointer(log_root, job.episode_id, mcap_path,
                               dir + "/" + job.episode_id + ".sidecar.json");
        }
    }

    const std::string safety_dir = options_.output_dir() + "/safety";
    autolink::common::EnsureDirectory(safety_dir);
    chain_.Save(safety_dir + "/chain.bin");

    ++episode_count_;
    AINFO << "recorder: flushed " << mcap_path
          << " admitted=" << job.header.admitted()
          << " upload=" << upload.upload;
}

void Recorder::Shutdown() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        subscriber_.Reset();
        if (episodes_.state().open) {
            auto closed = episodes_.Close(NowDualClock(time_source_), "shutdown");
            if (closed) {
                FlushLocked(closed->episode_id, true, &*closed);
            }
        }
    }
    StopFlushWorker();
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
