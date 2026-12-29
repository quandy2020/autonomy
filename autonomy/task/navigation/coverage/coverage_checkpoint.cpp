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

/** @brief Replace a file only after the complete new payload has been closed. */
void ReplaceFile(const fs::path& target, const std::string& payload) {
  const auto temporary = target.string() + ".tmp";
  std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output.write(payload.data(), static_cast<std::streamsize>(payload.size()));
  output.close();
  fs::rename(temporary, target);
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
  return "coverage-v1\n" + std::to_string(config.max_transport_poses) + "\n" +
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
  const fs::path root(config.checkpoint_directory);
  directory_ = root / goal.task_id();
  segment_count_ = segment_count;
  const auto identity = PlanIdentity(config, goal, plan, segment_count);
  const auto manifest = directory_ / "plan.bin";
  if (goal.save_progress()) {
    fs::create_directories(root);
    if (!fs::create_directory(directory_)) {
      throw RequestException("Coverage checkpoint already exists for task ID");
    }
    ReplaceFile(manifest, identity);
    WriteCursor(0);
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
  size_t remaining = 0;
  if (!(cursor >> completed_ >> remaining) || completed_ > segment_count_ ||
      remaining != segment_count_ - completed_ || cursor.get() != '\n' ||
      cursor.peek() != std::char_traits<char>::eof()) {
    throw RequestException("Invalid coverage progress cursor");
  }
  return completed_;
}

void CoverageCheckpoint::WriteCursor(size_t count) const {
  ReplaceFile(directory_ / "progress", std::to_string(count) + " " +
              std::to_string(segment_count_ - count) + "\n");
}

void CoverageCheckpoint::Commit(size_t completed_count) {
  if (completed_count != completed_ + 1 || completed_count > segment_count_) {
    throw RequestException("Nonsequential coverage checkpoint");
  }
  WriteCursor(completed_count);
  completed_ = completed_count;
}

}  // namespace autonomy::task::coverage
