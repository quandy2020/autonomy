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
 * @file pipeline_service.cpp
 * @brief Runnable L2-L6 Cloud Pipeline Daemon implementation.
 */

#include "cloud/pipeline_service.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unordered_map>
#include <vector>

#include "nlohmann/json.hpp"

#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {

namespace fs = std::filesystem;

CloudPipelineService::~CloudPipelineService() { Stop(); }

void CloudPipelineService::SetConversionWorkers(size_t workers) {
    conversion_workers_ = std::clamp<size_t>(workers, 1U, 16U);
}

common::Status CloudPipelineService::Init(
    const common::CloudPipelineOptions& opts, const ConvertOptions& conv_opts) {
    Stop();
    opts_ = opts;
    conv_opts_ = conv_opts;

    if (opts_.archive_dir().empty()) {
        opts_.set_archive_dir("/tmp/autoloop/cloud/archive");
    }
    if (opts_.ingest_dir().empty()) {
        opts_.set_ingest_dir("/tmp/autoloop/cloud/ingest");
    }
    if (opts_.publish_root().empty()) {
        opts_.set_publish_root("/tmp/autoloop/cloud/published");
    }
    if (opts_.http_bind_host().empty()) {
        opts_.set_http_bind_host("127.0.0.1");
    }
    if (opts_.conversion_workers() > 0) {
        SetConversionWorkers(opts_.conversion_workers());
    }
    const std::string cloud_root =
        fs::path(opts_.archive_dir()).parent_path().string();
    lerobot_root_ = common::JoinPath(cloud_root, "lerobot");

    if (!common::EnsureDirectory(opts_.archive_dir()) ||
        !common::EnsureDirectory(opts_.ingest_dir()) ||
        !common::EnsureDirectory(opts_.publish_root()) ||
        !common::EnsureDirectory(lerobot_root_)) {
        return common::Status::Error("mkdir cloud pipeline dirs failed");
    }

    receiver_ = std::make_unique<RecordReceiver>(opts_.archive_dir());
    s3_enabled_ = false;
    if (!opts_.s3_endpoint().empty() && !opts_.s3_bucket().empty()) {
        S3Config s3cfg;
        s3cfg.endpoint_url = opts_.s3_endpoint();
        s3cfg.bucket = opts_.s3_bucket();
        s3cfg.region =
            opts_.s3_region().empty() ? "us-east-1" : opts_.s3_region();
        if (const char* ak = std::getenv("AWS_ACCESS_KEY_ID"); ak != nullptr) {
            s3cfg.access_key = ak;
        }
        if (const char* sk = std::getenv("AWS_SECRET_ACCESS_KEY");
            sk != nullptr) {
            s3cfg.secret_key = sk;
        }
        object_store_ = std::make_unique<S3CompatibleObjectStore>(s3cfg);
        s3_enabled_ = true;
    } else {
        object_store_ = std::make_unique<LocalPosixObjectStore>(
            common::JoinPath(cloud_root, "objects"));
    }
    auto st = opts_.dedup_index_path().empty()
                  ? dedup_.Init()
                  : dedup_.Init(opts_.dedup_index_path());
    if (!st.ok()) return st;

    st = converter_.Init();
    if (!st.ok()) return st;

    st = opts_.metadata_db_path().empty()
             ? metadata_.Init()
             : metadata_.Init(opts_.metadata_db_path());
    if (!st.ok()) return st;

    st = labeler_.Init();
    if (!st.ok()) return st;

    const std::string review_path =
        opts_.review_queue_path().empty()
            ? common::JoinPath(cloud_root, "review_queue.jsonl")
            : opts_.review_queue_path();
    st = review_queue_.Init(review_path);
    if (!st.ok()) return st;

    st = regression_set_.Init();
    if (!st.ok()) return st;
    regression_set_path_ =
        opts_.regression_set_path().empty()
            ? common::JoinPath(cloud_root, "regression_set.jsonl")
            : opts_.regression_set_path();
    if (common::PathExists(regression_set_path_)) {
        std::string content;
        if (common::ReadFile(regression_set_path_, &content)) {
            std::istringstream iss(content);
            std::string line;
            while (std::getline(iss, line)) {
                auto j = nlohmann::json::parse(line, nullptr, false);
                if (j.is_discarded() || !j.is_object()) continue;
                RegressionScene sc;
                sc.scene_id = j.value("scene_id", "");
                sc.seed = j.value("seed", "");
                sc.baseline_success = j.value("baseline_success", true);
                if (!sc.scene_id.empty()) {
                    (void)regression_set_.AddScene(sc);
                }
            }
        }
    }

    const std::string trace_path =
        common::JoinPath(cloud_root, "trace_index.jsonl");
    st = trace_index_.Init(trace_path);
    if (!st.ok()) return st;

    initialized_ = true;
    return common::Status::OK();
}

common::Status CloudPipelineService::SaveRegressionScene(
    const RegressionScene& scene) const {
    if (regression_set_path_.empty()) {
        return common::Status::OK();
    }
    if (!common::EnsureDirectory(common::DirName(regression_set_path_))) {
        return common::Status::Error("mkdir regression dir failed");
    }
    nlohmann::json j = {{"scene_id", scene.scene_id},
                        {"seed", scene.seed},
                        {"baseline_success", scene.baseline_success}};
    std::ofstream out(regression_set_path_, std::ios::app);
    if (!out) {
        return common::Status::Error("open regression_set_path failed");
    }
    out << j.dump() << "\n";
    return out ? common::Status::OK()
               : common::Status::Error("write regression scene failed");
}

void CloudPipelineService::ConfigureWebRoutes() {
    static constexpr const char* kReviewHtml = R"HTML(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Autoloop L3 Human Review & Active-Learning Workbench</title>
<style>
  :root{--bg:#0f172a;--card:#1e293b;--fg:#e2e8f0;--muted:#94a3b8;--accent:#38bdf8;--ok:#22c55e;--warn:#f59e0b;--err:#ef4444;}
  body{margin:0;padding:24px;font-family:-apple-system,BlinkMacSystemFont,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--fg);}
  h1{margin:0 0 6px;font-size:22px;color:#fff;} .sub{color:var(--muted);font-size:13px;margin-bottom:18px;}
  .bar{display:flex;gap:12px;flex-wrap:wrap;margin-bottom:18px;align-items:center;}
  .stat{background:var(--card);padding:10px 16px;border-radius:8px;font-size:13px;}
  .stat b{font-size:18px;display:block;color:var(--accent);}
  input{background:#0b1220;color:var(--fg);border:1px solid #334155;border-radius:6px;padding:7px 10px;}
  table{width:100%;border-collapse:collapse;background:var(--card);border-radius:10px;overflow:hidden;font-size:13px;}
  th,td{padding:10px 12px;text-align:left;border-bottom:1px solid #334155;} th{color:var(--muted);font-weight:600;}
  .badge{padding:2px 8px;border-radius:99px;font-size:11px;font-weight:600;}
  .p0{background:#7f1d1d;color:#fecaca;} .p1{background:#78350f;color:#fde68a;} .p2,.p3{background:#1e3a5f;color:#bae6fd;}
  .st-approved{color:var(--ok);} .st-rejected{color:var(--err);} .st-pending{color:var(--warn);}
  button{border:none;border-radius:6px;padding:6px 10px;font-size:12px;cursor:pointer;margin-right:4px;font-weight:600;}
  .b-ok{background:var(--ok);color:#052e16;} .b-no{background:var(--err);color:#fff;} .b-reg{background:var(--accent);color:#082f49;}
</style>
</head>
<body>
<h1>Autoloop L3 Human Review Workbench</h1>
<div class="sub">Active-learning prioritized episode triage &amp; P0 failure-to-regression promotion</div>
<div class="bar">
  <div class="stat">Ingested<b id="s-ing">0</b></div>
  <div class="stat">Pending Review<b id="s-pend">0</b></div>
  <div class="stat">Regression Scenes<b id="s-reg">0</b></div>
  <label style="margin-left:auto;font-size:13px;">Reviewer: <input id="reviewer" value="qa_engineer"></label>
  <button class="b-reg" onclick="loadItems()">Refresh</button>
</div>
<table><thead><tr><th>Episode</th><th>Prio</th><th>Score</th><th>Robot</th><th>Policy / Git</th><th>State</th><th>Actions</th></tr></thead>
<tbody id="rows"><tr><td colspan="7">Loading...</td></tr></tbody></table>
<script>
async function loadItems(){
  const r=await fetch('/api/review/items'); const d=await r.json();
  document.getElementById('s-ing').textContent=d.stats.ingested_ok;
  document.getElementById('s-pend').textContent=d.pending_count;
  document.getElementById('s-reg').textContent=d.regression_count;
  const tb=document.getElementById('rows'); tb.innerHTML='';
  if(!d.items.length){tb.innerHTML='<tr><td colspan="7">No episodes queued yet.</td></tr>';return;}
  for(const it of d.items){
    const tr=document.createElement('tr');
    tr.innerHTML=`<td><code>${it.episode_id}</code></td>`+
      `<td><span class="badge p${it.priority}">P${it.priority}</span></td>`+
      `<td>${it.score.toFixed(2)}</td><td>${it.robot_id||'-'}</td>`+
      `<td>${it.policy_version||'-'} / <code>${(it.git_sha||'').slice(0,8)}</code></td>`+
      `<td class="st-${it.state}">${it.state}${it.reviewer?' ('+it.reviewer+')':''}</td>`+
      `<td><button class="b-ok" onclick="decide('${it.episode_id}','approve')">Approve</button>`+
      `<button class="b-no" onclick="decide('${it.episode_id}','reject')">Reject</button>`+
      `<button class="b-reg" onclick="decide('${it.episode_id}','promote_regression')">Promote P0</button></td>`;
    tb.appendChild(tr);
  }
}
async function decide(id,action){
  const reviewer=document.getElementById('reviewer').value||'reviewer';
  await fetch('/api/review/decide',{method:'POST',headers:{'Content-Type':'application/json'},
    body:JSON.stringify({episode_id:id,action:action,reviewer:reviewer,note:'workbench:'+action})});
  await loadItems();
}
loadItems();
</script>
</body></html>
)HTML";

    http_server_.SetCustomRouteHandler(
        [this](const std::string& method, const std::string& uri,
               const std::string& body, HttpCustomResponse* resp) -> bool {
            if (method == "GET" && (uri == "/review" || uri == "/review/")) {
                resp->status_code = 200;
                resp->status_text = "OK";
                resp->content_type = "text/html; charset=utf-8";
                resp->body = kReviewHtml;
                return true;
            }
            if (method == "GET" && uri == "/api/review/items") {
                std::vector<ReviewItem> items;
                CloudPipelineStats st;
                size_t reg_n = 0;
                size_t pend_n = 0;
                std::unordered_map<std::string, EpisodeMetaRecord> meta_map;
                std::vector<MiningCandidate> cands;
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    st = stats_;
                    reg_n = regression_set_.size();
                    pend_n = review_queue_.PendingCount();
                    items = review_queue_.ListAll();
                    for (const auto& it : items) {
                        auto rec = metadata_.Get(it.episode_id);
                        MiningCandidate mc;
                        mc.episode_id = it.episode_id;
                        mc.priority = it.priority;
                        if (rec.has_value()) {
                            mc.scene_tag = rec->policy_version;
                            mc.seed = rec->seed;
                            meta_map[it.episode_id] = *rec;
                        }
                        cands.push_back(std::move(mc));
                    }
                }
                const auto scored = miner_.MineTopK(cands, cands.size());
                std::unordered_map<std::string, double> score_map;
                for (const auto& s : scored) {
                    score_map[s.episode_id] = s.score;
                }
                std::sort(items.begin(), items.end(),
                          [&](const ReviewItem& a, const ReviewItem& b) {
                              const double sa = score_map[a.episode_id];
                              const double sb = score_map[b.episode_id];
                              if (sa != sb) return sa > sb;
                              return a.episode_id < b.episode_id;
                          });

                nlohmann::json arr = nlohmann::json::array();
                for (const auto& it : items) {
                    const char* st_str = "pending";
                    if (it.state == ReviewState::kClaimed) st_str = "claimed";
                    else if (it.state == ReviewState::kApproved) st_str = "approved";
                    else if (it.state == ReviewState::kRejected) st_str = "rejected";
                    nlohmann::json row = {
                        {"episode_id", it.episode_id},
                        {"priority", it.priority},
                        {"state", st_str},
                        {"reviewer", it.reviewer},
                        {"note", it.note},
                        {"score", score_map[it.episode_id]},
                    };
                    auto mit = meta_map.find(it.episode_id);
                    if (mit != meta_map.end()) {
                        row["robot_id"] = mit->second.robot_id;
                        row["policy_version"] = mit->second.policy_version;
                        row["git_sha"] = mit->second.git_sha;
                        row["seed"] = mit->second.seed;
                    }
                    arr.push_back(std::move(row));
                }
                nlohmann::json out = {
                    {"items", arr},
                    {"pending_count", pend_n},
                    {"regression_count", reg_n},
                    {"stats",
                     {{"ingested_ok", st.ingested_ok},
                      {"duplicates_skipped", st.duplicates_skipped},
                      {"rejected", st.rejected}}},
                };
                resp->status_code = 200;
                resp->status_text = "OK";
                resp->content_type = "application/json";
                resp->body = out.dump() + "\n";
                return true;
            }
            if (method == "POST" && uri == "/api/review/decide") {
                auto j = nlohmann::json::parse(body, nullptr, false);
                if (j.is_discarded() || !j.is_object()) {
                    resp->status_code = 400;
                    resp->status_text = "Bad Request";
                    resp->body = "{\"error\":\"invalid json\"}\n";
                    return true;
                }
                const std::string ep_id = j.value("episode_id", "");
                const std::string action = j.value("action", "");
                const std::string reviewer = j.value("reviewer", "reviewer");
                const std::string note = j.value("note", "");
                if (ep_id.empty() || action.empty()) {
                    resp->status_code = 400;
                    resp->status_text = "Bad Request";
                    resp->body = "{\"error\":\"missing episode_id or action\"}\n";
                    return true;
                }
                common::Status st;
                bool promoted = false;
                {
                    std::lock_guard<std::mutex> lock(mu_);
                    if (action == "approve") {
                        st = review_queue_.Approve(ep_id, reviewer, note);
                    } else if (action == "reject") {
                        st = review_queue_.Reject(ep_id, reviewer, note);
                    } else if (action == "promote_regression") {
                        st = review_queue_.Approve(ep_id, reviewer, note);
                        if (st.ok()) {
                            std::string seed = "0";
                            if (auto rec = metadata_.Get(ep_id);
                                rec.has_value() && !rec->seed.empty()) {
                                seed = rec->seed;
                            }
                            RegressionScene sc{"reg_" + ep_id, seed, true};
                            if (regression_set_.AddScene(sc).ok()) {
                                (void)SaveRegressionScene(sc);
                                promoted = true;
                            }
                        }
                    } else {
                        resp->status_code = 400;
                        resp->status_text = "Bad Request";
                        resp->body = "{\"error\":\"unknown action\"}\n";
                        return true;
                    }
                    if (st.ok()) {
                        (void)review_queue_.Save();
                    }
                }
                if (!st.ok()) {
                    resp->status_code = 404;
                    resp->status_text = "Not Found";
                    resp->body =
                        nlohmann::json({{"error", st.message()}}).dump() + "\n";
                    return true;
                }
                resp->status_code = 200;
                resp->status_text = "OK";
                resp->content_type = "application/json";
                resp->body = nlohmann::json({{"status", "ok"},
                                             {"episode_id", ep_id},
                                             {"action", action},
                                             {"promoted", promoted}})
                                 .dump() +
                             "\n";
                return true;
            }
            return false;
        });
}

void CloudPipelineService::ConfigureMetrics() {
    http_server_.SetExtraMetricsCallback([this]() {
        CloudPipelineStats s;
        size_t meta_n = 0;
        size_t trace_n = 0;
        size_t pend_n = 0;
        size_t reg_n = 0;
        {
            std::lock_guard<std::mutex> lock(mu_);
            s = stats_;
            meta_n = metadata_.size();
            trace_n = trace_index_.size();
            pend_n = review_queue_.PendingCount();
            reg_n = regression_set_.size();
        }
        std::ostringstream oss;
        oss << "# TYPE autoloop_cloud_ingested_total counter\n"
            << "autoloop_cloud_ingested_total " << s.ingested_ok << "\n"
            << "# TYPE autoloop_cloud_duplicates_total counter\n"
            << "autoloop_cloud_duplicates_total " << s.duplicates_skipped
            << "\n"
            << "# TYPE autoloop_cloud_rejected_total counter\n"
            << "autoloop_cloud_rejected_total " << s.rejected << "\n"
            << "# TYPE autoloop_cloud_metadata_episodes gauge\n"
            << "autoloop_cloud_metadata_episodes " << meta_n << "\n"
            << "# TYPE autoloop_cloud_trace_entries gauge\n"
            << "autoloop_cloud_trace_entries " << trace_n << "\n"
            << "# TYPE autoloop_cloud_review_pending gauge\n"
            << "autoloop_cloud_review_pending " << pend_n << "\n"
            << "# TYPE autoloop_cloud_regression_scenes gauge\n"
            << "autoloop_cloud_regression_scenes " << reg_n << "\n"
            << "# TYPE autoloop_cloud_conversion_workers gauge\n"
            << "autoloop_cloud_conversion_workers " << conversion_workers_
            << "\n";
        return oss.str();
    });
}

common::Status CloudPipelineService::Start() {
    if (!initialized_) {
        return common::Status::Error("pipeline service not initialized");
    }
    if (running_.load(std::memory_order_acquire)) {
        return common::Status::OK();
    }
    ConfigureMetrics();
    ConfigureWebRoutes();
    auto st = http_server_.Start(opts_.publish_root(), opts_.http_bind_host(),
                                 static_cast<uint16_t>(opts_.http_port()),
                                 opts_.ingest_dir());
    if (!st.ok()) {
        return st;
    }
    running_.store(true, std::memory_order_release);
    scanner_thread_ = std::thread(&CloudPipelineService::ScanLoop, this);
    return common::Status::OK();
}

common::Status CloudPipelineService::StartTls(
    const std::string& cert_pem_path, const std::string& key_pem_path,
    const std::string& client_ca_pem_path) {
    if (!initialized_) {
        return common::Status::Error("pipeline service not initialized");
    }
    if (running_.load(std::memory_order_acquire)) {
        return common::Status::OK();
    }
    ConfigureMetrics();
    ConfigureWebRoutes();
    auto st = http_server_.StartTls(
        opts_.publish_root(), cert_pem_path, key_pem_path,
        opts_.http_bind_host(), static_cast<uint16_t>(opts_.http_port()),
        opts_.ingest_dir(), 4U, client_ca_pem_path);
    if (!st.ok()) {
        return st;
    }
    running_.store(true, std::memory_order_release);
    scanner_thread_ = std::thread(&CloudPipelineService::ScanLoop, this);
    return common::Status::OK();
}

void CloudPipelineService::Stop() {
    running_.store(false, std::memory_order_release);
    if (scanner_thread_.joinable()) {
        scanner_thread_.join();
    }
    http_server_.Stop();
    if (initialized_) {
        std::lock_guard<std::mutex> lock(mu_);
        (void)dedup_.Save();
        (void)metadata_.Save();
        (void)review_queue_.Save();
        (void)trace_index_.Save();
    }
}

common::Status CloudPipelineService::ProcessEpisode(
    const std::string& episode_path) {
    if (!initialized_) {
        return common::Status::Error("pipeline service not initialized");
    }
    common::EpisodeSidecar sidecar;
    std::string mcap_path;
    auto st = RecordReceiver::Validate(episode_path, &sidecar, &mcap_path);
    if (!st.ok()) {
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.rejected;
        return st;
    }
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (dedup_.IsDuplicate(sidecar.content_sha256(),
                               sidecar.episode_id()) ||
            in_flight_ids_.count(sidecar.episode_id()) > 0) {
            ++stats_.duplicates_skipped;
            return common::Status::OK();
        }
        in_flight_ids_.insert(sidecar.episode_id());
    }

    struct InFlightGuard {
        std::mutex& mu;
        std::unordered_set<std::string>& set;
        std::string id;
        ~InFlightGuard() {
            std::lock_guard<std::mutex> lock(mu);
            set.erase(id);
        }
    } guard{mu_, in_flight_ids_, sidecar.episode_id()};

    // Heavy I/O + CPU work runs lock-free in parallel across conversion workers.
    st = receiver_->Ingest(episode_path, nullptr,
                           conv_opts_.require_plate_blur);
    if (!st.ok()) {
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.rejected;
        return st;
    }

    const std::string lerobot_ep =
        common::JoinPath(lerobot_root_, sidecar.episode_id());
    st = converter_.ConvertEpisode(episode_path, lerobot_ep, conv_opts_);
    if (!st.ok()) {
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.rejected;
        return st;
    }

    // Replicate converted LeRobot Parquet + metadata to configured IObjectStore (S3/POSIX).
    if (object_store_ != nullptr) {
        const std::string pq_local = common::JoinPath(
            lerobot_ep, "data/chunk-000/episode_000000.parquet");
        if (common::PathExists(pq_local)) {
            auto ost = object_store_->PutFile(
                "lerobot/" + sidecar.episode_id() + "/episode_000000.parquet",
                pq_local);
            if (!ost.ok() && s3_enabled_) {
                std::lock_guard<std::mutex> lock(mu_);
                ++stats_.rejected;
                return ost;
            }
        }
        const std::string info_local =
            common::JoinPath(lerobot_ep, "meta/info.json");
        if (common::PathExists(info_local)) {
            (void)object_store_->PutFile(
                "lerobot/" + sidecar.episode_id() + "/info.json", info_local);
        }
    }

    std::lock_guard<std::mutex> lock(mu_);
    auto dst = dedup_.Record(sidecar.episode_id(), sidecar.content_sha256());
    if (!dst.ok()) {
        ++stats_.duplicates_skipped;
        return common::Status::OK();
    }
    (void)dedup_.Save();

    st = metadata_.Put(sidecar);
    if (!st.ok()) {
        ++stats_.rejected;
        return st;
    }
    (void)labeler_.Label(sidecar);
    (void)review_queue_.Enqueue(sidecar.episode_id(), sidecar.priority());
    (void)review_queue_.Save();
    (void)trace_index_.Index({sidecar.episode_id(), sidecar.robot_id(),
                              sidecar.version().git_sha(),
                              sidecar.version().policy_version(), lerobot_ep});
    (void)trace_index_.Save();
    ++stats_.ingested_ok;
    return common::Status::OK();
}

size_t CloudPipelineService::ProcessEpisodesParallel(
    const std::vector<std::string>& episode_paths) {
    if (!initialized_ || episode_paths.empty()) {
        return 0;
    }
    const size_t n_workers =
        std::min<size_t>(conversion_workers_, episode_paths.size());
    if (n_workers <= 1U) {
        size_t ok = 0;
        for (const auto& p : episode_paths) {
            if (ProcessEpisode(p).ok()) ++ok;
        }
        return ok;
    }
    std::atomic<size_t> next_idx{0};
    std::atomic<size_t> ok_count{0};
    std::vector<std::thread> workers;
    workers.reserve(n_workers);
    for (size_t w = 0; w < n_workers; ++w) {
        workers.emplace_back([&]() {
            while (true) {
                const size_t i =
                    next_idx.fetch_add(1U, std::memory_order_relaxed);
                if (i >= episode_paths.size()) break;
                if (ProcessEpisode(episode_paths[i]).ok()) {
                    ok_count.fetch_add(1U, std::memory_order_relaxed);
                }
            }
        });
    }
    for (auto& t : workers) {
        if (t.joinable()) t.join();
    }
    return ok_count.load(std::memory_order_relaxed);
}

size_t CloudPipelineService::ScanIngestOnce() {
    if (!initialized_) {
        return 0;
    }
    std::error_code ec;
    if (!fs::is_directory(opts_.ingest_dir(), ec)) {
        return 0;
    }
    std::vector<std::string> ready_dirs;
    for (const auto& entry : fs::directory_iterator(opts_.ingest_dir(), ec)) {
        if (!entry.is_directory()) continue;
        const std::string ep_dir = entry.path().string();
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (attempted_dirs_.count(ep_dir) > 0) {
                continue;
            }
        }
        // Only trigger once sidecar/manifest has landed alongside .mcap (upload complete).
        common::EpisodeSidecar sc;
        if (!RecordReceiver::Validate(ep_dir, &sc).ok()) {
            continue;
        }
        ready_dirs.push_back(ep_dir);
    }
    if (ready_dirs.empty()) {
        return 0;
    }
    const size_t n_workers =
        std::min<size_t>(conversion_workers_, ready_dirs.size());
    std::atomic<size_t> next_idx{0};
    std::atomic<size_t> processed{0};
    std::vector<std::thread> workers;
    workers.reserve(n_workers);
    for (size_t w = 0; w < n_workers; ++w) {
        workers.emplace_back([&]() {
            while (true) {
                const size_t i =
                    next_idx.fetch_add(1U, std::memory_order_relaxed);
                if (i >= ready_dirs.size()) break;
                const auto st = ProcessEpisode(ready_dirs[i]);
                if (st.ok()) {
                    {
                        std::lock_guard<std::mutex> lock(mu_);
                        attempted_dirs_.insert(ready_dirs[i]);
                    }
                    processed.fetch_add(1U, std::memory_order_relaxed);
                }
            }
        });
    }
    for (auto& t : workers) {
        if (t.joinable()) t.join();
    }
    return processed.load(std::memory_order_relaxed);
}

CloudPipelineStats CloudPipelineService::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

void CloudPipelineService::ScanLoop() {
    while (running_.load(std::memory_order_acquire)) {
        (void)ScanIngestOnce();
        for (int i = 0; i < 10 && running_.load(std::memory_order_acquire);
             ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
    }
}

}  // namespace cloud
}  // namespace autoloop
