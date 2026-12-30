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
 * @file review_queue.cpp
 * @brief Human-in-the-loop review state machine with atomic persistence.
 */

#include "cloud/governance/human_review/review_queue.hpp"

#include <algorithm>
#include <filesystem>
#include <sstream>

#include "common/base/json_util.hpp"
#include "common/base/path_util.hpp"

namespace autoloop {
namespace cloud {
namespace {

std::string StateName(ReviewState s) {
    switch (s) {
        case ReviewState::kPending:
            return "pending";
        case ReviewState::kClaimed:
            return "claimed";
        case ReviewState::kApproved:
            return "approved";
        case ReviewState::kRejected:
            return "rejected";
    }
    return "pending";
}

ReviewState ParseState(const std::string& s) {
    if (s == "claimed") return ReviewState::kClaimed;
    if (s == "approved") return ReviewState::kApproved;
    if (s == "rejected") return ReviewState::kRejected;
    return ReviewState::kPending;
}

}  // namespace

common::Status ReviewQueue::Init() {
    std::lock_guard<std::mutex> lock(mu_);
    ok_ = true;
    return common::Status::OK();
}

common::Status ReviewQueue::Init(const std::string& queue_path) {
    std::lock_guard<std::mutex> lock(mu_);
    queue_path_ = queue_path;
    items_.clear();
    if (!queue_path_.empty() && common::PathExists(queue_path_)) {
        std::string content;
        if (!common::ReadFile(queue_path_, &content)) {
            return common::Status::Error("read review queue");
        }
        std::istringstream in(content);
        std::string line;
        while (std::getline(in, line)) {
            if (line.empty()) continue;
            ReviewItem it;
            std::string st;
            std::string prio;
            if (!common::JsonGetString(line, "episode_id", &it.episode_id) ||
                it.episode_id.empty()) {
                continue;
            }
            if (common::JsonGetString(line, "state", &st)) {
                it.state = ParseState(st);
            }
            if (common::JsonGetString(line, "priority", &prio) && !prio.empty()) {
                try {
                    it.priority = std::stoi(prio);
                } catch (...) {
                    it.priority = 0;
                }
            }
            common::JsonGetString(line, "reviewer", &it.reviewer);
            common::JsonGetString(line, "note", &it.note);
            items_[it.episode_id] = std::move(it);
        }
    }
    ok_ = true;
    return common::Status::OK();
}

common::Status ReviewQueue::Enqueue(const std::string& episode_id,
                                    int32_t priority) {
    if (episode_id.empty()) {
        return common::Status::Error("empty episode_id");
    }
    std::lock_guard<std::mutex> lock(mu_);
    if (items_.count(episode_id) > 0) {
        return common::Status::Error("already queued");
    }
    ReviewItem item;
    item.episode_id = episode_id;
    item.priority = priority;
    item.state = ReviewState::kPending;
    items_[episode_id] = std::move(item);
    ok_ = true;
    return common::Status::OK();
}

std::optional<ReviewItem> ReviewQueue::ClaimNext(const std::string& reviewer) {
    if (reviewer.empty()) {
        return std::nullopt;
    }
    std::lock_guard<std::mutex> lock(mu_);
    ReviewItem* best = nullptr;
    for (auto& [_, item] : items_) {
        if (item.state != ReviewState::kPending) {
            continue;
        }
        if (best == nullptr || item.priority < best->priority ||
            (item.priority == best->priority &&
             item.episode_id < best->episode_id)) {
            best = &item;
        }
    }
    if (best == nullptr) {
        return std::nullopt;
    }
    best->state = ReviewState::kClaimed;
    best->reviewer = reviewer;
    return *best;
}

common::Status ReviewQueue::Approve(const std::string& episode_id,
                                    const std::string& reviewer,
                                    const std::string& note) {
    if (episode_id.empty() || reviewer.empty()) {
        return common::Status::Error("invalid approve args");
    }
    std::lock_guard<std::mutex> lock(mu_);
    auto it = items_.find(episode_id);
    if (it == items_.end()) {
        return common::Status::Error("not found");
    }
    it->second.state = ReviewState::kApproved;
    it->second.reviewer = reviewer;
    it->second.note = note;
    return common::Status::OK();
}

common::Status ReviewQueue::Reject(const std::string& episode_id,
                                   const std::string& reviewer,
                                   const std::string& note) {
    if (episode_id.empty() || reviewer.empty()) {
        return common::Status::Error("invalid reject args");
    }
    std::lock_guard<std::mutex> lock(mu_);
    auto it = items_.find(episode_id);
    if (it == items_.end()) {
        return common::Status::Error("not found");
    }
    it->second.state = ReviewState::kRejected;
    it->second.reviewer = reviewer;
    it->second.note = note;
    return common::Status::OK();
}

std::optional<ReviewItem> ReviewQueue::Get(
    const std::string& episode_id) const {
    std::lock_guard<std::mutex> lock(mu_);
    auto it = items_.find(episode_id);
    if (it == items_.end()) {
        return std::nullopt;
    }
    return it->second;
}

std::vector<ReviewItem> ReviewQueue::ListAll() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<ReviewItem> out;
    out.reserve(items_.size());
    for (const auto& [_, item] : items_) {
        out.push_back(item);
    }
    std::sort(out.begin(), out.end(),
              [](const ReviewItem& a, const ReviewItem& b) {
                  if (a.priority != b.priority) return a.priority < b.priority;
                  return a.episode_id < b.episode_id;
              });
    return out;
}

std::vector<std::string> ReviewQueue::ApprovedIds() const {
    std::lock_guard<std::mutex> lock(mu_);
    std::vector<std::string> out;
    for (const auto& [id, item] : items_) {
        if (item.state == ReviewState::kApproved) {
            out.push_back(id);
        }
    }
    return out;
}

size_t ReviewQueue::PendingCount() const {
    std::lock_guard<std::mutex> lock(mu_);
    size_t n = 0;
    for (const auto& [_, item] : items_) {
        if (item.state == ReviewState::kPending) {
            ++n;
        }
    }
    return n;
}

common::Status ReviewQueue::Save() const {
    std::lock_guard<std::mutex> lock(mu_);
    if (queue_path_.empty()) {
        return common::Status::OK();
    }
    const std::string dir = common::DirName(queue_path_);
    if (!dir.empty() && !common::EnsureDirectory(dir)) {
        return common::Status::Error("mkdir review dir");
    }
    std::ostringstream oss;
    for (const auto& [_, item] : items_) {
        oss << common::JsonObject({
                   {"episode_id", item.episode_id},
                   {"priority", std::to_string(item.priority)},
                   {"state", StateName(item.state)},
                   {"reviewer", item.reviewer},
                   {"note", item.note},
               })
            << '\n';
    }
    const std::string tmp = queue_path_ + ".tmp";
    if (!common::WriteFile(tmp, oss.str())) {
        return common::Status::Error("write review tmp");
    }
    std::error_code ec;
    std::filesystem::rename(tmp, queue_path_, ec);
    if (ec) {
        std::filesystem::remove(tmp, ec);
        return common::Status::Error("rename review queue");
    }
    return common::Status::OK();
}

}  // namespace cloud
}  // namespace autoloop
