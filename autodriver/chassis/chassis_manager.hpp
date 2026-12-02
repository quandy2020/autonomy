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
 * @file chassis_manager.hpp
 * @brief Orchestrates ChassisDriver + Autolink with shared abstractions.
 *
 * Channels:
 *   cmd_vel      : TwistStamped
 *   mode_cmd     : std_msgs/String (arm / estop / walk / …)
 *   tool_cmd     : std_msgs/String (brush=1) — optional
 *   state        : RobotState (active_cmd_id carries operational mode)
 *   mode_state   : std_msgs/String mode+intent
 *   capability   : std_msgs/String JSON profile
 *   event / odom : RobotEvent / Odometry
 */

#ifndef AUTODRIVER_CHASSIS_CHASSIS_MANAGER_HPP_
#define AUTODRIVER_CHASSIS_CHASSIS_MANAGER_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <limits>
#include <thread>

#include "autodriver/config.hpp"
#include "chassis/capability.hpp"
#include "chassis/chassis_driver.hpp"
#include "chassis/operational_mode.hpp"
#include "chassis/safety_gate.hpp"
#include "autolink/common/macros.hpp"
#include "autolink/node/node.hpp"
#include "autolink/node/reader.hpp"
#include "autolink/node/writer.hpp"
#include <automsgs/msgs/nav_msgs/odometry.pb.h>
#include <automsgs/msgs/std_msgs/string.pb.h>

namespace autodriver {
namespace chassis {

/**
 * @class autodriver::chassis::ChassisManager
 * @brief Creates vendor ChassisDriver and wires Autolink + SafetyGate / modes.
 *
 * Responsibilities: backend factory, capability advertise, mode FSM, tool
 * routing, velocity clamp + watchdog, periodic RobotState / Odometry publish.
 * Does not link autonomy/vehicle.
 */
class ChassisManager {
public:
  /**
   * @brief SharedPtr / ConstSharedPtr aliases and Class::make_shared().
   */
  AUTOLINK_SHARED_PTR_DEFINITIONS(ChassisManager)

  /**
   * @brief Disable copy construction and copy assignment.
   */
  DISALLOW_COPY_AND_ASSIGN(ChassisManager)

  /**
   * @brief Construct an idle manager; call Start() to create driver and Autolink IO.
   */
  ChassisManager() = default;

  /**
   * @brief Destructor; calls Stop() to join the publish thread and release IO.
   */
  ~ChassisManager();

  /**
   * @brief Create driver and Autolink IO when config.chassis.enable.
   * @param[in] node Existing Autolink node (usually bridge::Publisher::GetNode()).
   * @param[in] config Full autodriver config; only chassis fields are used.
   * @return true if chassis is disabled, or started successfully.
   */
  bool Start(autolink::Node* node, const Config& config);

  /**
   * @brief Stop the state-publish thread, E-stop the driver if running, then
   *        tear down Autolink readers/writers and release the vendor driver.
   */
  void Stop();

  /**
   * @brief Query whether the manager publish loop is active.
   * @return true after a successful Start() and before Stop().
   */
  bool IsRunning() const { return running_.load(); }

  /**
   * @brief Access the owned vendor ChassisDriver.
   * @return Non-owning pointer to the driver, or nullptr if not started /
   *         chassis disabled / Start failed.
   */
  ChassisDriver* GetDriver() { return driver_.get(); }

  /**
   * @brief Current capability profile (valid after Start when chassis enabled).
   */
  const CapabilityProfile& capability() const { return capability_; }

  /**
   * @brief Operational mode FSM (thread-safe accessors on the controller).
   */
  const OperationalModeController& modes() const { return modes_; }

private:
  using StringMsg = ::automsgs::msgs::std_msgs::String;

  /**
   * @brief Autolink cmd_vel callback: SafetyGate clamp/gate then ApplyVelocityCommand.
   * @param[in] msg Incoming TwistStamped; ignored when null or not running.
   */
  void HandleVelocityCommand(const std::shared_ptr<ChassisCommand>& msg);

  /**
   * @brief Autolink mode String callback (arm / estop / walk / …).
   * @param[in] msg std_msgs/String payload.
   */
  void HandleModeCommand(const std::shared_ptr<StringMsg>& msg);

  /**
   * @brief Autolink tool String callback (brush=1); routed to ApplyToolCommand.
   * @param[in] msg std_msgs/String payload.
   */
  void HandleToolCommand(const std::shared_ptr<StringMsg>& msg);

  /**
   * @brief Forward vendor RobotEvent; update mode FSM on FAULT / E-STOP.
   * @param[in] event Event produced by ChassisDriver::EmitChassisEvent.
   */
  void HandleDriverEvent(const ChassisEvent& event);

  /**
   * @brief Background loop: watchdog, ReadChassisState, publish state/odom/capability.
   */
  void RunStatePublishLoop();

  /**
   * @brief Check if the last cmd_vel expired watchdog / source lease.
   * @param[in] now_ns Steady-clock timestamp in nanoseconds.
   * @param[out] driver_out Populated with driver if a zero-twist stop is needed.
   * @return true when caller must apply a zero-twist stop outside mutex_.
   * @pre Caller holds mutex_.
   */
  bool CheckCommandWatchdogLocked(std::uint64_t now_ns,
                                  ChassisDriver::SharedPtr* driver_out);

  /** @brief Publish capability JSON (call outside mutex_). */
  void PublishCapability(const std::string& json);

  /** @brief Publish mode,intent string (call outside mutex_). */
  void PublishModeState(const std::string& mode_state);

  /**
   * @brief Write operational mode into RobotState.active_cmd_id / motion flags.
   * @param[in,out] state Driver sample to enrich.
   * @param[in] mode Operational mode snapshot.
   * @param[in] mode_name String name of @p mode.
   */
  static void EnrichStateWithMode(ChassisState* state, OperationalMode mode,
                                  const std::string& mode_name);

  /**
   * @brief Build CapabilityProfile from YAML chassis block.
   * @param[in] options Cached Config::Chassis.
   */
  CapabilityProfile BuildCapability(const Config::Chassis& options) const;

  /**
   * @brief Build SafetyLimits from YAML chassis block.
   * @param[in] options Cached Config::Chassis.
   */
  SafetyLimits BuildSafetyLimits(const Config::Chassis& options) const;

  autolink::Node* node_{nullptr};  ///< Shared Autolink node (not owned).
  Config::Chassis options_;        ///< Cached chassis YAML block.
  ChassisDriver::SharedPtr driver_{nullptr};  ///< Vendor driver from registry.
  CapabilityProfile capability_;   ///< Advertised once / periodically.
  std::string capability_json_;    ///< Pre-serialized capability JSON.
  OperationalModeController modes_;  ///< Shared mode FSM (guarded by mutex_).
  std::unique_ptr<SafetyGate> safety_;  ///< Clamp + watchdog + mode gate.

  std::shared_ptr<autolink::Reader<ChassisCommand>> cmd_reader_{nullptr};
  std::shared_ptr<autolink::Reader<StringMsg>> mode_reader_{nullptr};
  std::shared_ptr<autolink::Reader<StringMsg>> tool_reader_{nullptr};
  std::shared_ptr<autolink::Writer<ChassisState>> state_writer_{nullptr};
  std::shared_ptr<autolink::Writer<ChassisEvent>> event_writer_{nullptr};
  std::shared_ptr<autolink::Writer<automsgs::msgs::nav_msgs::Odometry>>
      odom_writer_{nullptr};
  std::shared_ptr<autolink::Writer<StringMsg>> capability_writer_{nullptr};
  std::shared_ptr<autolink::Writer<StringMsg>> mode_state_writer_{nullptr};

  mutable std::mutex mutex_;         ///< Guards modes_, watchdog timers, driver_.
  std::uint64_t last_cmd_ns_ = 0;    ///< Steady-clock ns of last cmd_vel.
  std::uint64_t last_source_cmd_ns_ = 0;  ///< Last accepted Unix stamp.
  std::uint64_t command_deadline_ns_ =
      std::numeric_limits<std::uint64_t>::max();  ///< Steady source expiry.
  LocomotionIntent last_applied_intent_{
      LocomotionIntent::kUnspecified};  ///< Deduplicates driver intent calls.
  int capability_tick_ = 0;         ///< Republish capability every N ticks.
  std::atomic<bool> running_{false}; ///< Publish loop active.
  std::thread publish_thread_;       ///< RunStatePublishLoop worker.
};

}  // namespace chassis
}  // namespace autodriver

#endif  // AUTODRIVER_CHASSIS_CHASSIS_MANAGER_HPP_
