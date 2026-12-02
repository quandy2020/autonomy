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

/**
 * @file chassis_manager.cpp
 * @brief ChassisManager + SafetyGate / capability / mode / tool (implementation).
 */

#include "chassis/chassis_manager.hpp"

#include <chrono>

#include "chassis/backend_registry.hpp"
#include "chassis/convert.hpp"
#include "chassis/motion_command.hpp"
#include "chassis/stub/driver.hpp"
#include "chassis/tool_command.hpp"
#include "autolink/common/log.hpp"
#include "autolink/time/duration.hpp"
#include <automsgs/msgs/vehicle_msgs/robot_event_type.pb.h>
#include <automsgs/msgs/time_utils.hpp>

namespace autodriver {
namespace chassis {
namespace {

using Odometry = automsgs::msgs::nav_msgs::Odometry;
using StringMsg = automsgs::msgs::std_msgs::String;

std::uint64_t ReadSteadyTimeNanoseconds() {
  using clock = std::chrono::steady_clock;
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
          clock::now().time_since_epoch())
          .count());
}

bool ParseOptionalBool(const std::string& text, bool* out) {
  if (out == nullptr || text.empty()) {
    return false;
  }
  if (text == "1" || text == "true" || text == "True" || text == "yes") {
    *out = true;
    return true;
  }
  if (text == "0" || text == "false" || text == "False" || text == "no") {
    *out = false;
    return true;
  }
  return false;
}

}  // namespace

ChassisManager::~ChassisManager() { Stop(); }

CapabilityProfile ChassisManager::BuildCapability(
    const Config::Chassis& options) const {
  CapabilityProfile profile;
  profile.chassis_id = options.id.empty() ? "chassis/base" : options.id;
  profile.backend = options.backend;
  profile.locomotion.type = ParseLocomotionType(options.locomotion);
  ApplyLocomotionTypeDefaults(&profile.locomotion);
  profile.locomotion.max_linear_speed = options.max_linear_speed;
  profile.locomotion.max_angular_speed = options.max_angular_speed;
  profile.locomotion.max_linear_accel = options.max_linear_accel;
  profile.locomotion.min_turning_radius = options.min_turning_radius;
  bool flag = false;
  if (ParseOptionalBool(options.supports_lateral, &flag)) {
    profile.locomotion.supports_lateral = flag;
  }
  if (ParseOptionalBool(options.supports_inplace_turn, &flag)) {
    profile.locomotion.supports_inplace_turn = flag;
  }
  profile.has_dock = options.has_dock;
  profile.has_tool_channel = !options.tool_cmd_channel.empty();
  profile.has_joint_bypass = options.has_joint_bypass;
  profile.require_arm = options.require_arm;
  profile.tools = options.tools;
  return profile;
}

SafetyLimits ChassisManager::BuildSafetyLimits(
    const Config::Chassis& options) const {
  SafetyLimits limits;
  limits.model = BuildCapability(options).locomotion;
  limits.require_arm = options.require_arm;
  limits.watchdog_ms = options.watchdog_ms;
  limits.command_max_age_ms = options.command_max_age_ms;
  return limits;
}

bool ChassisManager::Start(autolink::Node* node, const Config& config) {
  Stop();
  options_ = config.chassis;
  if (!options_.enable) {
    return true;
  }
  if (options_.command_max_age_ms < 0) {
    AERROR << "ChassisManager: command_max_age_ms must be nonnegative";
    return false;
  }
  if (node == nullptr) {
    AERROR << "ChassisManager: null Autolink node";
    return false;
  }

  (void)&CreateStubChassisDriver;

  // Forward locomotion into params so vendor backends can derive defaults
  // without coupling ChassisManager to any specific vendor.
  if (!options_.locomotion.empty() && options_.params.count("locomotion") == 0) {
    options_.params["locomotion"] = options_.locomotion;
  }

  capability_ = BuildCapability(options_);
  capability_json_ = CapabilityProfileToJson(capability_);
  safety_ = std::make_unique<SafetyGate>(BuildSafetyLimits(options_));

  ChassisId id = capability_.chassis_id;
  driver_ = ChassisBackendRegistry::Instance().CreateDriver(
      options_.backend, id, options_.params);
  if (!driver_) {
    AERROR << "ChassisManager: failed to create backend=" << options_.backend;
    return false;
  }
  driver_->SetEventCallback(
      [this](const ChassisEvent& event) { HandleDriverEvent(event); });
  if (!driver_->Start()) {
    AERROR << "ChassisManager: driver Start() failed";
    driver_.reset();
    return false;
  }

  node_ = node;
  state_writer_ = node_->CreateWriter<ChassisState>(options_.state_channel);
  if (!options_.event_channel.empty()) {
    event_writer_ = node_->CreateWriter<ChassisEvent>(options_.event_channel);
  }
  if (!options_.odom_channel.empty()) {
    odom_writer_ = node_->CreateWriter<Odometry>(options_.odom_channel);
  }
  if (!options_.capability_channel.empty()) {
    capability_writer_ =
        node_->CreateWriter<StringMsg>(options_.capability_channel);
  }
  if (!options_.mode_state_channel.empty()) {
    mode_state_writer_ =
        node_->CreateWriter<StringMsg>(options_.mode_state_channel);
  }

  cmd_reader_ = node_->CreateReader<ChassisCommand>(
      options_.cmd_vel_channel,
      [this](const std::shared_ptr<ChassisCommand>& msg) {
        HandleVelocityCommand(msg);
      });
  if (!options_.mode_cmd_channel.empty()) {
    mode_reader_ = node_->CreateReader<StringMsg>(
        options_.mode_cmd_channel,
        [this](const std::shared_ptr<StringMsg>& msg) {
          HandleModeCommand(msg);
        });
  }
  if (!options_.tool_cmd_channel.empty()) {
    tool_reader_ = node_->CreateReader<StringMsg>(
        options_.tool_cmd_channel,
        [this](const std::shared_ptr<StringMsg>& msg) {
          HandleToolCommand(msg);
        });
  }

  std::string initial_mode_state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_cmd_ns_ = ReadSteadyTimeNanoseconds();
    last_source_cmd_ns_ = 0;
    command_deadline_ns_ = std::numeric_limits<std::uint64_t>::max();
    last_applied_intent_ = LocomotionIntent::kUnspecified;
    capability_tick_ = 0;
    initial_mode_state = modes_.ModeString() + "," + modes_.IntentString();
  }
  running_ = true;
  publish_thread_ = std::thread([this] { RunStatePublishLoop(); });

  PublishCapability(capability_json_);
  PublishModeState(initial_mode_state);

  AINFO << "ChassisManager started backend=" << options_.backend << " id=" << id
        << " locomotion=" << LocomotionTypeToString(capability_.locomotion.type)
        << " require_arm=" << (options_.require_arm ? "true" : "false")
        << " cmd=" << options_.cmd_vel_channel
        << " state=" << options_.state_channel;
  return true;
}

void ChassisManager::Stop() {
  const bool was_running = running_.exchange(false);
  if (publish_thread_.joinable()) {
    publish_thread_.join();
  }
  cmd_reader_.reset();
  mode_reader_.reset();
  tool_reader_.reset();

  ChassisDriver::SharedPtr driver;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    driver = std::move(driver_);
    last_applied_intent_ = LocomotionIntent::kUnspecified;
  }
  if (driver) {
    if (was_running) {
      driver->TriggerEmergencyStop();
      std::lock_guard<std::mutex> lock(mutex_);
      modes_.NotifyEStop();
    }
    driver->Stop();
    driver.reset();
  }

  state_writer_.reset();
  event_writer_.reset();
  odom_writer_.reset();
  capability_writer_.reset();
  mode_state_writer_.reset();
  safety_.reset();
  node_ = nullptr;
}

void ChassisManager::HandleVelocityCommand(
    const std::shared_ptr<ChassisCommand>& msg) {
  if (!msg || !safety_ || !running_.load()) {
    return;
  }

  const ChassisCommand cmd = safety_->ClampVelocity(*msg);
  using automsgs::msgs::builtin_interfaces::TimeNow;
  using automsgs::msgs::builtin_interfaces::TimeToNanoseconds;
  const auto received_ns = ReadSteadyTimeNanoseconds();
  const bool checks_source = safety_->limits().command_max_age_ms > 0;
  const auto wall_ns = checks_source ? TimeToNanoseconds(TimeNow()) : 0;

  ChassisDriver::SharedPtr driver;
  std::optional<std::uint64_t> deadline;
  LocomotionIntent intent_to_apply = LocomotionIntent::kUnspecified;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!driver_ || !safety_->AllowsMotion(modes_)) {
      ADEBUG << "ChassisManager: twist rejected (mode=" << modes_.ModeString()
             << ")";
      return;
    }
    deadline = safety_->CommandDeadline(*msg, wall_ns, received_ns,
                                        last_source_cmd_ns_);
    if (!deadline) {
      return;
    }
    driver = driver_;
    const LocomotionIntent current_intent = modes_.intent();
    if (current_intent != LocomotionIntent::kUnspecified &&
        current_intent != last_applied_intent_) {
      intent_to_apply = current_intent;
    }
  }

  if (!driver->ApplyVelocityCommand(cmd)) {
    return;
  }
  if (intent_to_apply != LocomotionIntent::kUnspecified) {
    if (driver->ApplyLocomotionIntent(intent_to_apply)) {
      std::lock_guard<std::mutex> lock(mutex_);
      last_applied_intent_ = intent_to_apply;
    }
  }

  const bool non_zero = IsNonZeroTwist(cmd);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last_cmd_ns_ = received_ns;
    command_deadline_ns_ = *deadline;
    if (checks_source) {
      last_source_cmd_ns_ = TimeToNanoseconds(msg->header().stamp());
    }
    modes_.NotifyMotionApplied(non_zero);
  }
}

void ChassisManager::HandleModeCommand(
    const std::shared_ptr<StringMsg>& msg) {
  if (!msg || !running_.load()) {
    return;
  }

  ChassisDriver::SharedPtr driver;
  bool trigger_estop = false;
  LocomotionIntent intent_to_apply = LocomotionIntent::kUnspecified;
  std::string mode_str;
  std::string intent_str;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::string error;
    if (!modes_.HandleModeCommand(msg->data(), &error)) {
      AWARN << "ChassisManager: mode command rejected: " << msg->data() << " ("
            << error << ")";
      return;
    }
    driver = driver_;
    trigger_estop = (modes_.mode() == OperationalMode::kEStop);
    if (modes_.intent() != LocomotionIntent::kUnspecified &&
        modes_.intent() != last_applied_intent_) {
      intent_to_apply = modes_.intent();
    }
    mode_str = modes_.ModeString();
    intent_str = modes_.IntentString();
  }

  // Driver IO and Autolink publishing happen outside mutex_ to prevent
  // self-deadlock when a driver emits an event synchronously inside E-stop.
  if (driver) {
    if (trigger_estop) {
      driver->TriggerEmergencyStop();
    }
    if (intent_to_apply != LocomotionIntent::kUnspecified) {
      if (driver->ApplyLocomotionIntent(intent_to_apply)) {
        std::lock_guard<std::mutex> lock(mutex_);
        last_applied_intent_ = intent_to_apply;
      }
    }
  }
  PublishModeState(mode_str + "," + intent_str);
  AINFO << "ChassisManager: mode=" << mode_str << " intent=" << intent_str;
}

void ChassisManager::HandleToolCommand(
    const std::shared_ptr<StringMsg>& msg) {
  if (!msg || !running_.load()) {
    return;
  }
  ToolCommand tool;
  if (!ParseToolCommand(msg->data(), &tool)) {
    AWARN << "ChassisManager: bad tool command: " << msg->data();
    return;
  }
  ChassisDriver::SharedPtr driver;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    driver = driver_;
  }
  if (!driver) {
    return;
  }
  if (!driver->ApplyToolCommand(tool)) {
    AWARN << "ChassisManager: tool unsupported by backend: " << tool.name;
  }
}

void ChassisManager::HandleDriverEvent(const ChassisEvent& event) {
  std::string mode_state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (event.type() ==
        ::automsgs::msgs::vehicle_msgs::ROBOT_EVENT_EMERGENCY_STOP) {
      modes_.NotifyEStop();
    } else if (event.type() ==
               ::automsgs::msgs::vehicle_msgs::ROBOT_EVENT_FAULT) {
      modes_.NotifyFault();
    }
    mode_state = modes_.ModeString() + "," + modes_.IntentString();
  }
  if (event_writer_) {
    event_writer_->Write(event);
  }
  PublishModeState(mode_state);
}

bool ChassisManager::CheckCommandWatchdogLocked(
    std::uint64_t now_ns, ChassisDriver::SharedPtr* driver_out) {
  if (!safety_ || !driver_) {
    return false;
  }
  if (now_ns < command_deadline_ns_ &&
      !safety_->WatchdogExpired(now_ns, last_cmd_ns_)) {
    return false;
  }
  if (!safety_->AllowsMotion(modes_)) {
    return false;
  }
  modes_.NotifyMotionApplied(false);
  if (driver_out != nullptr) {
    *driver_out = driver_;
  }
  return true;
}

void ChassisManager::PublishCapability(const std::string& json) {
  if (!capability_writer_) {
    return;
  }
  StringMsg msg;
  msg.set_data(json);
  capability_writer_->Write(msg);
}

void ChassisManager::PublishModeState(const std::string& mode_state) {
  if (!mode_state_writer_) {
    return;
  }
  StringMsg msg;
  msg.set_data(mode_state);
  mode_state_writer_->Write(msg);
}

void ChassisManager::EnrichStateWithMode(ChassisState* state,
                                         OperationalMode mode,
                                         const std::string& mode_name) {
  if (state == nullptr) {
    return;
  }
  // Convention: active_cmd_id carries operational mode for downstream without
  // a proto bump. Prefer mode_state_channel when available.
  state->set_active_cmd_id(mode_name);
  if (mode == OperationalMode::kEStop || mode == OperationalMode::kFault) {
    state->set_motion_enabled(false);
  }
}

void ChassisManager::RunStatePublishLoop() {
  const int period_ms =
      options_.odom_period_ms > 0 ? options_.odom_period_ms : 20;
  const int cap_period =
      options_.capability_period_ticks > 0 ? options_.capability_period_ticks
                                           : 1;
  while (running_.load()) {
    const std::uint64_t now_ns = ReadSteadyTimeNanoseconds();
    ChassisDriver::SharedPtr driver;
    ChassisDriver::SharedPtr watchdog_driver;
    bool need_watchdog_stop = false;
    bool publish_cap = false;
    OperationalMode mode_snapshot = OperationalMode::kIdle;
    std::string mode_name;
    std::string mode_state;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      need_watchdog_stop = CheckCommandWatchdogLocked(now_ns, &watchdog_driver);
      driver = driver_;
      mode_snapshot = modes_.mode();
      mode_name = modes_.ModeString();
      mode_state = mode_name + "," + modes_.IntentString();
      if (++capability_tick_ >= cap_period) {
        capability_tick_ = 0;
        publish_cap = true;
      }
    }

    // All driver IO and Autolink Write() calls run outside mutex_ so slow
    // telemetry never stalls /cmd_vel delivery.
    if (need_watchdog_stop && watchdog_driver) {
      ChassisCommand stop;
      FillTimestampFromNanoseconds(stop.mutable_header()->mutable_stamp(),
                                   now_ns);
      watchdog_driver->ApplyVelocityCommand(stop);
    }
    if (driver) {
      ChassisState state;
      if (driver->ReadChassisState(&state)) {
        if (state.global_frame().empty()) {
          state.set_global_frame(options_.odom_frame_id);
        }
        EnrichStateWithMode(&state, mode_snapshot, mode_name);
        if (state_writer_) {
          state_writer_->Write(state);
        }
        if (odom_writer_) {
          Odometry odom;
          ConvertRobotStateToOdometry(state, options_.odom_frame_id,
                                      options_.base_frame_id, &odom);
          odom_writer_->Write(odom);
        }
      }
    }
    PublishModeState(mode_state);
    if (publish_cap) {
      PublishCapability(capability_json_);
    }
    autolink::Duration(static_cast<int64_t>(period_ms) * 1'000'000).Sleep();
  }
}

}  // namespace chassis
}  // namespace autodriver
