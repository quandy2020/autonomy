/*
 * Copyright 2026 Autodriver contributors duyongquan (quandy2020@126.com)
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */


#include "autonomy/task/navigation/coverage/coverage_checkpoint.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <system_error>
#include <utility>
#include <cmath>
#include <fstream>
#include <string>

namespace autonomy::task::coverage {
namespace {

namespace fs = std::filesystem;

/** @brief Reject path separators and special directory names in external IDs. */
bool ValidTaskId(const std::string& id) {
  return !id.empty() && id.size() <= 128 &&
         id.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ"
                              "0123456789_-") == std::string::npos;
}

/// Synchronize file contents or the directory entry publishing a replacement.
void SyncPath(const fs::path& path) {
  const int fd = ::open(path.c_str(), O_RDONLY | O_CLOEXEC);
  if (fd < 0) throw std::system_error(errno, std::generic_category(), path.string());
  const int error = ::fsync(fd) == 0 ? 0 : errno;
  const int closed = ::close(fd);
  if (error || closed != 0) {
    throw std::system_error(error ? error : errno, std::generic_category(),
                            path.string());
  }
}

/// Publish fully written data before persisting its directory entry.
void ReplaceFile(const fs::path& target, const std::string& payload) {
  const auto temporary = target.string() + ".tmp";
  std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output.write(payload.data(), static_cast<std::streamsize>(payload.size()));
  output.close();
  SyncPath(temporary);
  fs::rename(temporary, target);
  SyncPath(target.parent_path());
}

/// Store only observed geometry, never controller commands.
void AppendObservations(const F2CPath& trace, size_t first,
                        proto::WorkObservationChunk* chunk) {
  for (size_t i = first; i < trace.size(); ++i) {
    const auto& state = trace[i];
    auto* saved = chunk->add_states();
    saved->set_x(state.point.GetX());
    saved->set_y(state.point.GetY());
    saved->set_angle(state.angle);
    saved->set_len(state.len);
  }
}

void AppendChecked(const proto::PathState& state, F2CPath* path) {
  if (!std::isfinite(state.x()) || !std::isfinite(state.y()) ||
      !std::isfinite(state.angle()) || !std::isfinite(state.len()) ||
      state.len() <= 0.0) {
    throw RequestException("Invalid saved work geometry");
  }
  path->AddState({state.x(), state.y()}, state.angle(), state.len());
}

/** @brief Exact comparison excludes planning times, debug output and stamps. */
std::string PlanIdentity(const Configuration& config,
                         const NavigateAction::Goal& goal,
                         const ComputeAction::Result& plan, size_t count) {
  auto identity = goal;
  identity.clear_save_progress();
  identity.clear_resume_from_checkpoint();
  identity.clear_timeout_sec();
  identity.clear_navigate_to_start();
  if (identity.controller_id().empty()) {
    identity.set_controller_id(config.controller_id);
  }
  proto::PathComponents route;
  route.set_frame_id(plan.nav_path().header().frame_id());
  *route.mutable_states() = plan.coverage_path().states();
  std::string request;
  std::string states;
  if (!identity.SerializeToString(&request) || !route.SerializeToString(&states)) {
    throw RequestException("Cannot serialize coverage checkpoint");
  }
  // Segment roles and chunk boundaries changed in v2. Never reuse a v1
  // cursor whose index can now identify a different work interval.
  const double width = goal.request().has_robot_radius()
                           ? 2.0 * goal.request().robot_radius()
                           : config.operation_width;
  return "coverage-v2\n" + std::to_string(width) + "\n" +
         std::to_string(config.max_transport_poses) + "\n" +
         std::to_string(count) + "\n" + std::to_string(request.size()) + "\n" +
         request + states;
}

}  // namespace

size_t CoverageCheckpoint::Open(const Configuration& config,
                                const NavigateAction::Goal& goal,
                                const ComputeAction::Result& plan,
                                size_t segment_count) {
  if (!directory_.empty() || config.checkpoint_directory.empty() ||
      !ValidTaskId(goal.task_id()) || segment_count == 0 ||
      goal.save_progress() == goal.resume_from_checkpoint()) {
    throw RequestException("Invalid coverage checkpoint mode, root or task ID");
  }
  track_work_ = goal.track_work();
  allow_deferral_ = goal.defer_blocked_work();
  const fs::path root(config.checkpoint_directory);
  directory_ = root / goal.task_id();
  const auto identity = PlanIdentity(config, goal, plan, segment_count);
  const auto manifest = directory_ / "plan.bin";
  if (goal.save_progress()) {
    fs::create_directories(root);
    if (!fs::create_directory(directory_)) {
      throw RequestException("Coverage checkpoint already exists for task ID");
    }
    SyncPath(root);
    ReplaceFile(manifest, identity);
    WriteCursor(0, segment_count, {});
    segment_count_ = segment_count;
    return 0;
  }
  if (fs::is_symlink(directory_) || !fs::is_regular_file(manifest) ||
      fs::file_size(manifest) != identity.size()) {
    throw RequestException("Missing or incompatible coverage checkpoint");
  }
  std::ifstream input(manifest, std::ios::binary);
  char buffer[8192];
  for (size_t offset = 0; offset < identity.size();) {
    const size_t bytes = std::min(sizeof(buffer), identity.size() - offset);
    if (!input.read(buffer, static_cast<std::streamsize>(bytes)) ||
        identity.compare(offset, bytes, buffer, bytes) != 0) {
      throw RequestException("Coverage request or planned route has changed");
    }
    offset += bytes;
  }
  std::ifstream cursor(directory_ / "progress");
  size_t completed = 0;
  size_t remaining = 0;
  if (!(cursor >> completed >> remaining) || completed > segment_count ||
      remaining != segment_count - completed) {
    throw RequestException("Invalid coverage progress cursor");
  }
  if (allow_deferral_) {
    size_t count = 0;
    if (!(cursor >> count) || count >= segment_count) {
      throw RequestException("Invalid deferred segment count");
    }
    for (size_t i = 0; i < count; ++i) {
      size_t id = 0;
      if (!(cursor >> id) || id >= segment_count - 1 ||
          (i > 0 && id <= deferred_.back()) || id >= completed + i) {
        throw RequestException("Invalid deferred segment index");
      }
      deferred_.push_back(id);
    }
  }
  if (cursor.get() != '\n' || cursor.peek() != std::char_traits<char>::eof()) {
    throw RequestException("Unexpected data in coverage cursor");
  }
  segment_count_ = segment_count;
  const auto pending = directory_ / "pending.pb";
  if (track_work_ && fs::exists(pending)) {
    std::ifstream file(pending, std::ios::binary);
    if (!file || !restored_pending_.ParseFromIstream(&file) ||
        restored_pending_.states_size() == 0 ||
        restored_pending_.completed_segments() > completed) {
      throw RequestException("Invalid pending coverage observations");
    }
    // A newer cursor already incorporates the old snapshot in its work chunk.
    if (restored_pending_.completed_segments() < completed) restored_pending_.Clear();
    F2CPath checked;
    for (const auto& state : restored_pending_.states()) AppendChecked(state, &checked);
    size_t previous = 0;
    for (const auto end : restored_pending_.prefix_ends()) {
      if (end <= previous || end > checked.size()) {
        throw RequestException("Invalid pending work interval");
      }
      previous = end;
    }
  }
  restored_count_ = completed;
  completed_ = completed;
  return completed_;
}

void CoverageCheckpoint::WriteCursor(
    size_t count, size_t total, const std::vector<size_t>& deferred) const {
  std::string payload = std::to_string(count) + " " + std::to_string(total - count);
  if (allow_deferral_) {
    payload += " " + std::to_string(deferred.size());
    for (const auto id : deferred) payload += " " + std::to_string(id);
  }
  ReplaceFile(directory_ / "progress", payload + "\n");
}

F2CPath CoverageCheckpoint::LoadPriorWork() const {
  F2CPath path;
  if (!track_work_) return path;
  for (size_t i = 1; i <= restored_count_; ++i) {
    std::ifstream file(directory_ / ("work-" + std::to_string(i) + ".pb"),
                       std::ios::binary);
    proto::WorkObservationChunk chunk;
    if (!file || !chunk.ParseFromIstream(&file) ||
        chunk.completed_segments() != i) {
      throw RequestException("Missing or invalid saved work observations");
    }
    for (const auto& state : chunk.states()) AppendChecked(state, &path);
  }
  for (const auto& state : restored_pending_.states()) AppendChecked(state, &path);
  return path;
}

std::vector<F2CPath> CoverageCheckpoint::RestoredPrefixes() const {
  std::vector<F2CPath> intervals;
  int first = 0;
  for (const auto end : restored_pending_.prefix_ends()) {
    auto& interval = intervals.emplace_back();
    while (first < static_cast<int>(end)) {
      AppendChecked(restored_pending_.states(first++), &interval);
    }
  }
  return intervals;
}

void CoverageCheckpoint::Snapshot(const F2CPath& trace, size_t first_state,
                                  bool continuous, bool flush) {
  if (!track_work_) return;
  if (pending_write_.valid()) {
    if (!flush && pending_write_.wait_for(std::chrono::seconds(0)) !=
                      std::future_status::ready) return;
    pending_write_.get();
  }
  if (first_state >= trace.size()) return;
  proto::WorkObservationChunk chunk;
  if (completed_ == restored_count_) chunk = restored_pending_;
  chunk.set_completed_segments(completed_);
  const int previous = chunk.states_size();
  AppendObservations(trace, first_state, &chunk);
  const int intervals = chunk.prefix_ends_size();
  const bool contiguous = previous == 0 ||
      (intervals > 0 && chunk.prefix_ends(intervals - 1) == static_cast<uint64_t>(previous));
  if (continuous && completed_ < segment_count_ && contiguous) {
    chunk.add_prefix_ends(chunk.states_size());
  }
  const auto path = directory_ / "pending.pb";
  auto write = [path, data = std::move(chunk)] {
    std::string payload;
    if (!data.SerializeToString(&payload)) {
      throw RequestException("Cannot encode pending coverage observations");
    }
    ReplaceFile(path, payload);
  };
  if (flush) {
    write();
  } else {
    pending_write_ = std::async(std::launch::async, std::move(write));
  }
}

void CoverageCheckpoint::Commit(size_t completed_count, const F2CPath* trace,
                                size_t first_state,
                                const std::vector<size_t>& deferred) {
  if (completed_count != completed_ + 1 || completed_count > segment_count_) {
    throw RequestException("Nonsequential coverage checkpoint");
  }
  if ((!allow_deferral_ && !deferred.empty()) ||
      deferred.size() < deferred_.size() ||
      !std::equal(deferred_.begin(), deferred_.end(), deferred.begin())) {
    throw RequestException("Inconsistent deferred work history");
  }
  for (size_t i = deferred_.size(); i < deferred.size(); ++i) {
    if (deferred[i] != completed_ + i || deferred[i] >= segment_count_ - 1) {
      throw RequestException("Only the next pending segment may be deferred");
    }
  }
  if (track_work_) {
    if (!trace || first_state > trace->size()) {
      throw RequestException("Missing work trace for checkpoint");
    }
    proto::WorkObservationChunk chunk;
    if (pending_write_.valid()) pending_write_.get();
    if (completed_ == restored_count_) {
      *chunk.mutable_states() = restored_pending_.states();
    }
    chunk.set_completed_segments(completed_count);
    AppendObservations(*trace, first_state, &chunk);
    std::string payload;
    if (!chunk.SerializeToString(&payload)) {
      throw RequestException("Cannot encode work observations");
    }
    // An interruption before cursor replacement leaves an uncommitted file.
    ReplaceFile(directory_ / ("work-" + std::to_string(completed_count) + ".pb"),
                payload);
  }
  WriteCursor(completed_count, segment_count_, deferred);
  deferred_ = deferred;
  completed_ = completed_count;
}

}  // namespace autonomy::task::coverage
