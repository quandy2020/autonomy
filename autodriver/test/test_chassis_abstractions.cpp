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
 * @file test_chassis_abstractions.cpp
 * @brief Unit tests for locomotion / mode / safety / tool / capability.
 */

#include "chassis/backend_register.hpp"
#include "chassis/capability.hpp"
#include "chassis/chassis_component.hpp"
#include "chassis/chassis_driver.hpp"
#include "chassis/chassis_manager.hpp"
#include "chassis/locomotion_model.hpp"
#include "chassis/operational_mode.hpp"
#include "chassis/safety_gate.hpp"
#include "chassis/tool_command.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <fstream>
#include <thread>

#include "autolink/autolink.hpp"
#include "autolink/init.hpp"
#include <automsgs/msgs/geometry_msgs/twist_stamped.pb.h>
#include <automsgs/msgs/std_msgs/string.pb.h>

namespace {

TEST(ChassisLocomotion, ParseAliases) {
  EXPECT_EQ(autodriver::chassis::ParseLocomotionType("diff"),
            autodriver::chassis::LocomotionType::kDifferential);
  EXPECT_EQ(autodriver::chassis::ParseLocomotionType("mecanum"),
            autodriver::chassis::LocomotionType::kOmnidirectional);
  EXPECT_EQ(autodriver::chassis::ParseLocomotionType("quadruped"),
            autodriver::chassis::LocomotionType::kLegged);
  EXPECT_EQ(autodriver::chassis::ParseLocomotionType("wheel_leg"),
            autodriver::chassis::LocomotionType::kWheelLegged);
}

TEST(ChassisCapability, JsonContainsLocomotion) {
  autodriver::chassis::CapabilityProfile profile;
  profile.chassis_id = "chassis/base";
  profile.backend = "stub";
  profile.locomotion.type = autodriver::chassis::LocomotionType::kDifferential;
  profile.tools = {"brush"};
  const std::string json =
      autodriver::chassis::CapabilityProfileToJson(profile);
  EXPECT_NE(json.find("\"locomotion\":\"differential\""), std::string::npos);
  EXPECT_NE(json.find("\"brush\""), std::string::npos);
}

TEST(ChassisOperationalMode, ArmAndEStop) {
  autodriver::chassis::OperationalModeController modes;
  EXPECT_TRUE(modes.HandleModeCommand("arm"));
  EXPECT_EQ(modes.mode(), autodriver::chassis::OperationalMode::kArmed);
  EXPECT_TRUE(modes.AllowsMotion(true));
  EXPECT_TRUE(modes.HandleModeCommand("estop"));
  EXPECT_EQ(modes.mode(), autodriver::chassis::OperationalMode::kEStop);
  EXPECT_FALSE(modes.AllowsMotion(false));
  EXPECT_TRUE(modes.HandleModeCommand("clear_estop"));
  EXPECT_EQ(modes.mode(), autodriver::chassis::OperationalMode::kIdle);
}

TEST(ChassisSafetyGate, ZerosLateralWhenNotSupported) {
  autodriver::chassis::SafetyLimits limits;
  limits.model.type = autodriver::chassis::LocomotionType::kDifferential;
  limits.model.supports_lateral = false;
  limits.model.max_linear_speed = 1.0;
  limits.model.max_angular_speed = 1.0;
  autodriver::chassis::SafetyGate gate(limits);

  autodriver::chassis::ChassisCommand in;
  in.mutable_twist()->mutable_linear()->set_x(2.0);
  in.mutable_twist()->mutable_linear()->set_y(0.5);
  in.mutable_twist()->mutable_angular()->set_z(0.1);
  const autodriver::chassis::ChassisCommand out = gate.ClampVelocity(in);
  EXPECT_NEAR(out.twist().linear().x(), 1.0, 1e-6);
  EXPECT_NEAR(out.twist().linear().y(), 0.0, 1e-6);
}

TEST(ChassisSafetyGate, SourceLeaseRejectsLateAndReplayedCommands) {
  autodriver::chassis::SafetyLimits limits;
  limits.command_max_age_ms = 200;
  autodriver::chassis::SafetyGate gate(limits);
  autodriver::chassis::ChassisCommand command;
  constexpr std::uint64_t kStamp = 10'000'000'000ULL;
  constexpr std::uint64_t kSteady = 3'000'000'000ULL;

  EXPECT_FALSE(gate.CommandDeadline(command, kStamp, kSteady, 0));
  auto* stamp = command.mutable_header()->mutable_stamp();
  stamp->set_sec(10);
  EXPECT_EQ(gate.CommandDeadline(command, kStamp + 150'000'000, kSteady, 0),
            kSteady + 50'000'000);
  EXPECT_FALSE(gate.CommandDeadline(command, kStamp + 200'000'000, kSteady, 0));
  EXPECT_FALSE(gate.CommandDeadline(command, kStamp - 1, kSteady, 0));
  EXPECT_FALSE(gate.CommandDeadline(command, kStamp + 1, kSteady, kStamp));
  EXPECT_FALSE(gate.CommandDeadline(command, kStamp + 10, kSteady, kStamp + 1));
  stamp->set_nanosec(1'000'000'000);
  EXPECT_FALSE(gate.CommandDeadline(command, kStamp, kSteady, 0));
}

TEST(ChassisToolCommand, ParseEnableDisable) {
  autodriver::chassis::ToolCommand cmd;
  ASSERT_TRUE(autodriver::chassis::ParseToolCommand("brush=1", &cmd));
  EXPECT_EQ(cmd.name, "brush");
  EXPECT_TRUE(cmd.enable);
  ASSERT_TRUE(autodriver::chassis::ParseToolCommand("blade=off", &cmd));
  EXPECT_EQ(cmd.name, "blade");
  EXPECT_FALSE(cmd.enable);
}

class CountingChassisDriver final : public autodriver::chassis::ChassisDriver {
public:
  explicit CountingChassisDriver(autodriver::chassis::ChassisId id)
      : id_(std::move(id)) {}

  const autodriver::chassis::ChassisId& GetChassisId() const override {
    return id_;
  }
  bool Start() override {
    running_.store(true);
    return true;
  }
  void Stop() override { running_.store(false); }
  bool IsRunning() const override { return running_.load(); }

  bool ApplyVelocityCommand(
      const autodriver::chassis::ChassisCommand&) override {
    vel_calls_.fetch_add(1);
    return true;
  }
  bool ApplyLocomotionIntent(
      autodriver::chassis::LocomotionIntent intent) override {
    last_intent_ = intent;
    intent_calls_.fetch_add(1);
    return true;
  }
  bool ReadChassisState(autodriver::chassis::ChassisState* state) override {
    if (state == nullptr) {
      return false;
    }
    state->set_global_frame("odom");
    state->set_motion_enabled(true);
    return true;
  }
  bool TriggerEmergencyStop() override {
    autodriver::chassis::ChassisEvent ev;
    ev.set_type(
        ::automsgs::msgs::vehicle_msgs::ROBOT_EVENT_EMERGENCY_STOP);
    EmitChassisEvent(ev);
    return true;
  }

  std::atomic<int> vel_calls_{0};
  std::atomic<int> intent_calls_{0};
  autodriver::chassis::LocomotionIntent last_intent_{
      autodriver::chassis::LocomotionIntent::kUnspecified};

private:
  autodriver::chassis::ChassisId id_;
  std::atomic<bool> running_{false};
};

autodriver::chassis::ChassisDriver* CreateCountingChassisDriver(
    const autodriver::chassis::ChassisId& id,
    const autodriver::hardware::DriverParams&) {
  return new CountingChassisDriver(id);
}

REGISTER_CHASSIS_BACKEND(counting_test, "counting_test",
                         CreateCountingChassisDriver);

TEST(ChassisManagerRuntime, ModeEStopNoDeadlockAndIntentDeduplicated) {
  static const bool kInit = []() {
    autolink::Init("test_chassis_abstractions");
    return true;
  }();
  (void)kInit;

  auto node = autolink::CreateNode("test_chassis_mgr_node");
  ASSERT_NE(node, nullptr);

  autodriver::Config cfg;
  cfg.chassis.enable = true;
  cfg.chassis.backend = "counting_test";
  cfg.chassis.cmd_vel_channel = "/test/chassis/cmd_vel";
  cfg.chassis.mode_cmd_channel = "/test/chassis/mode";
  cfg.chassis.mode_state_channel = "/test/chassis/mode_state";
  cfg.chassis.state_channel = "/test/chassis/state";
  cfg.chassis.odom_channel = "/test/chassis/odom";
  cfg.chassis.event_channel = "/test/chassis/event";
  cfg.chassis.capability_channel = "/test/chassis/capability";
  cfg.chassis.watchdog_ms = 5000;
  cfg.chassis.odom_period_ms = 20;

  autodriver::chassis::ChassisManager mgr;
  ASSERT_TRUE(mgr.Start(node.get(), cfg));
  auto* drv = dynamic_cast<CountingChassisDriver*>(mgr.GetDriver());
  ASSERT_NE(drv, nullptr);

  auto mode_writer =
      node->CreateWriter<automsgs::msgs::std_msgs::String>("/test/chassis/mode");
  auto cmd_writer =
      node->CreateWriter<autodriver::chassis::ChassisCommand>(
          "/test/chassis/cmd_vel");
  ASSERT_NE(mode_writer, nullptr);
  ASSERT_NE(cmd_writer, nullptr);

  // Set intent once, then publish multiple twists — intent must not spam.
  automsgs::msgs::std_msgs::String walk_msg;
  walk_msg.set_data("walk");
  mode_writer->Write(walk_msg);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));

  for (int i = 0; i < 5; ++i) {
    autodriver::chassis::ChassisCommand tw;
    tw.mutable_twist()->mutable_linear()->set_x(0.2);
    cmd_writer->Write(tw);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_GE(drv->vel_calls_.load(), 1);
  EXPECT_EQ(drv->intent_calls_.load(), 1);

  // Synchronous event emission inside TriggerEmergencyStop must not deadlock.
  automsgs::msgs::std_msgs::String estop_msg;
  estop_msg.set_data("estop");
  mode_writer->Write(estop_msg);
  std::this_thread::sleep_for(std::chrono::milliseconds(80));
  EXPECT_EQ(mgr.modes().mode(), autodriver::chassis::OperationalMode::kEStop);

  mgr.Stop();
}

TEST(ChassisComponentRuntime, ComponentZeroReaderInitAndShutdown) {
  static const bool kInit = []() {
    autolink::Init("test_chassis_abstractions");
    return true;
  }();
  (void)kInit;

  const std::string yaml_path = "/tmp/test_autodriver_chassis_comp.yaml";
  {
    std::ofstream out(yaml_path);
    out << "chassis:\n"
        << "  enable: true\n"
        << "  backend: stub\n"
        << "  cmd_vel_channel: /test/comp/cmd_vel\n"
        << "  state_channel: /test/comp/state\n"
        << "  odom_channel: /test/comp/odom\n";
  }

  autolink::proto::ComponentConfig cfg;
  cfg.set_name("test_chassis_comp_node");
  cfg.set_config_file_path(yaml_path);

  auto comp = std::make_shared<autodriver::chassis::ChassisComponent>();
  ASSERT_TRUE(comp->Initialize(cfg));
  comp->Shutdown();
}

}  // namespace
