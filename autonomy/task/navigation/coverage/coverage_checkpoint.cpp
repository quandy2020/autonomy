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
#include <limits>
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

// Keep the last observation mutable even on an exact block boundary.
constexpr int kBlockSize = 256;

/// Reuse block slots across segments. Only pending.pb publishes a slot.
fs::path BlockPath(const fs::path& directory, size_t end) {
  return directory / ("pending-" + std::to_string(end) + ".pb");
}

void PublishChunk(const fs::path& path, const proto::WorkObservationChunk& chunk) {
  std::string payload;
  if (!chunk.SerializeToString(&payload)) {
    throw RequestException("Cannot encode work observations");
  }
  ReplaceFile(path, payload);
}

/// Publish immutable blocks before atomically replacing the tail and its index.
size_t PublishSnapshot(const fs::path& directory, size_t frozen,
                       proto::WorkObservationChunk& chunk) {
  int offset = 0;
  while (chunk.states_size() - offset > kBlockSize) {
    proto::WorkObservationChunk block;
    block.set_completed_segments(chunk.completed_segments());
    frozen += kBlockSize;
    block.set_frozen_states(frozen);
    for (int i = 0; i < kBlockSize; ++i) {
      block.add_states()->Swap(chunk.mutable_states(offset++));
    }
    PublishChunk(BlockPath(directory, frozen), block);
  }
  if (frozen > 0) {
    chunk.set_frozen_states(frozen);
    while (offset < chunk.states_size()) {
      chunk.add_pending_tail()->Swap(chunk.mutable_states(offset++));
    }
    chunk.clear_states();
  }
  PublishChunk(directory / "pending.pb", chunk);
  return frozen;
}

/// Reassemble a published prefix before validating global dispatch boundaries.
size_t RestoreBlocks(const fs::path& directory, proto::WorkObservationChunk& chunk) {
  const auto frozen = chunk.frozen_states();
  if (frozen == 0 && chunk.pending_tail_size() == 0 && chunk.states_size() > 0) {
    return 0;  // Single-file v2 snapshot.
  }
  if (frozen == 0 || frozen % kBlockSize != 0 ||
      frozen > static_cast<uint64_t>(std::numeric_limits<int>::max() - chunk.pending_tail_size()) ||
      chunk.states_size() != 0 || chunk.pending_tail_size() == 0 ||
      chunk.pending_tail_size() > kBlockSize) {
    throw RequestException("Invalid pending coverage block index");
  }
  for (size_t end = kBlockSize; end <= frozen; end += kBlockSize) {
    std::ifstream file(BlockPath(directory, end), std::ios::binary);
    proto::WorkObservationChunk block;
    if (!file || !block.ParseFromIstream(&file) ||
        block.completed_segments() != chunk.completed_segments() ||
        block.frozen_states() != end || block.states_size() != kBlockSize ||
        block.pending_tail_size() != 0 || block.prefix_ends_size() != 0) {
      throw RequestException("Missing or invalid pending coverage block");
    }
    for (auto& state : *block.mutable_states()) chunk.add_states()->Swap(&state);
  }
  for (auto& state : *chunk.mutable_pending_tail()) chunk.add_states()->Swap(&state);
  chunk.clear_pending_tail();
  chunk.clear_frozen_states();
  return frozen;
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

void ValidateObservation(const proto::PathState& state) {
  if (!std::isfinite(state.x()) || !std::isfinite(state.y()) ||
      !std::isfinite(state.angle()) || !std::isfinite(state.len()) ||
      state.len() <= 0.0) {
    throw RequestException("Invalid saved work geometry");
  }
}

void AppendChecked(const proto::PathState& state, F2CPath* path) {
  ValidateObservation(state);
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
  const double width = ToolWidth(goal.request(), config);
  const char* format = config.merge_speed_segments ? "coverage-v2-merged\n" : "coverage-v2\n";
  return format + std::to_string(width) + "\n" +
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
  const auto pending = directory_ / "pending.pb";
  if (track_work_ && fs::exists(pending)) {
    std::ifstream file(pending, std::ios::binary);
    if (!file || !restored_pending_.ParseFromIstream(&file) ||
        (restored_pending_.states_size() == 0 && restored_pending_.pending_tail_size() == 0) ||
        restored_pending_.completed_segments() > completed) {
      throw RequestException("Invalid pending coverage observations");
    }
    // A newer cursor already incorporates the old snapshot in its work chunk.
    if (restored_pending_.completed_segments() < completed) {
      restored_pending_.Clear();
    } else {
      frozen_states_ = RestoreBlocks(directory_, restored_pending_);
    }
    for (const auto& state : restored_pending_.states()) ValidateObservation(state);
    size_t previous = 0;
    for (const auto end : restored_pending_.prefix_ends()) {
      if (end <= previous || end > static_cast<uint64_t>(restored_pending_.states_size())) {
        throw RequestException("Invalid pending work interval");
      }
      previous = end;
    }
  }
  segment_count_ = segment_count;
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
  if (segment_count_ == 0) throw RequestException("Coverage checkpoint is not open");
  if (pending_write_.valid()) {
    if (!flush && pending_write_.wait_for(std::chrono::seconds(0)) !=
                      std::future_status::ready) return;
    frozen_states_ = pending_write_.get();
  }
  if (first_state >= trace.size()) return;
  proto::WorkObservationChunk chunk;
  chunk.set_completed_segments(completed_);
  const size_t previous =
      completed_ == restored_count_ ? restored_pending_.states_size() : 0;
  if (trace.size() - first_state > std::numeric_limits<int>::max() - previous) {
    throw RequestException("Too many observations for a coverage checkpoint");
  }
  if (frozen_states_ >= previous + (trace.size() - first_state)) {
    throw RequestException("Pending work trace shrank below its saved prefix");
  }
  if (previous > 0) {
    *chunk.mutable_prefix_ends() = restored_pending_.prefix_ends();
    for (size_t i = frozen_states_; i < previous; ++i) {
      *chunk.add_states() = restored_pending_.states(static_cast<int>(i));
    }
  }
  const size_t skip = frozen_states_ > previous ? frozen_states_ - previous : 0;
  AppendObservations(trace, first_state + skip, &chunk);
  const int intervals = chunk.prefix_ends_size();
  const bool contiguous = previous == 0 ||
      (intervals > 0 && chunk.prefix_ends(intervals - 1) == static_cast<uint64_t>(previous));
  if (continuous && completed_ < segment_count_ && contiguous) {
    chunk.add_prefix_ends(frozen_states_ + chunk.states_size());
  }
  auto write = [directory = directory_, frozen = frozen_states_,
                data = std::move(chunk)]() mutable {
    return PublishSnapshot(directory, frozen, data);
  };
  if (flush) {
    frozen_states_ = write();
  } else {
    pending_write_ = std::async(std::launch::async, std::move(write));
  }
}

void CoverageCheckpoint::Commit(size_t completed_count, const F2CPath* trace,
                                size_t first_state,
                                const std::vector<size_t>& deferred,
                                bool resumed_front) {
  if (completed_count != completed_ + 1 || completed_count > segment_count_) {
    throw RequestException("Nonsequential coverage checkpoint");
  }
  // Completing a queued chunk advances the count and shortens the queue
  // together. Their sum (the next primary index) must remain unchanged.
  if (resumed_front) {
    if (!allow_deferral_ || deferred_.empty() ||
        completed_ >= segment_count_ - deferred_.size() ||
        deferred.size() + 1 != deferred_.size() ||
        !std::equal(deferred.begin(), deferred.end(), deferred_.begin() + 1)) {
      throw RequestException("Invalid deferred work completion");
    }
  } else {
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
    // An interruption before cursor replacement leaves an uncommitted file.
    PublishChunk(directory_ / ("work-" + std::to_string(completed_count) + ".pb"),
                 chunk);
  }
  WriteCursor(completed_count, segment_count_, deferred);
  deferred_ = deferred;
  completed_ = completed_count;
  frozen_states_ = 0;
}

}  // namespace autonomy::task::coverage
