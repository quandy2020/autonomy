/*
 * Copyright 2026 The Openbot Authors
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

#include "autonomy/vehicle/vehicle.hpp"

#include "autonomy/vehicle/motion/kinematics_control.hpp"
#include "gtest/gtest.h"

namespace autonomy::vehicle {
namespace {

proto::VehicleModel MakeTestModel() {
    proto::VehicleModel model;
    model.set_vehicle_type(proto::VEHICLE_TYPE_UGV);
    model.set_vehicle_id("ugv-01");
    model.set_vehicle_name("test_rover");
    model.set_max_linear_speed(2.0);
    model.set_max_reverse_speed(0.8);
    model.set_max_angular_speed(1.5);
    model.set_max_linear_acceleration(1.2);
    model.set_max_angular_acceleration(2.5);
    return model;
}

TEST(VehicleTest, RejectsOperationsBeforeInitialize) {
    Vehicle vehicle("unit_test_vehicle");
    proto::VehicleInfo info;
    proto::KinematicsControlCommand cmd;

    EXPECT_FALSE(vehicle.GetVehicleInfo(nullptr));
    EXPECT_FALSE(vehicle.GetVehicleInfo(&info));
    EXPECT_FALSE(vehicle.ApplyCommand(cmd));
}

TEST(VehicleTest, InitializesIdentityAndCachesCommand) {
    Vehicle vehicle("unit_test_vehicle");
    ASSERT_TRUE(vehicle.Initialize(MakeTestModel()));

    proto::VehicleInfo info;
    EXPECT_FALSE(vehicle.GetVehicleInfo(nullptr));
    ASSERT_TRUE(vehicle.GetVehicleInfo(&info));
    EXPECT_EQ(info.vehicle_type(), proto::VEHICLE_TYPE_UGV);
    EXPECT_EQ(info.vehicle_id(), "ugv-01");
    EXPECT_EQ(info.vehicle_name(), "test_rover");

    proto::KinematicsControlCommand cmd;
    cmd.mutable_velocity()->mutable_linear()->set_x(1.25);
    cmd.mutable_velocity()->mutable_angular()->set_z(-0.5);
    cmd.mutable_acceleration()->mutable_linear()->set_x(0.4);
    ASSERT_TRUE(vehicle.ApplyCommand(cmd));

    proto::VehicleInfo updated;
    ASSERT_TRUE(vehicle.GetVehicleInfo(&updated));
    EXPECT_DOUBLE_EQ(updated.velocity().linear().x(), 1.25);
    EXPECT_DOUBLE_EQ(updated.velocity().angular().z(), -0.5);
    EXPECT_DOUBLE_EQ(updated.acceleration().linear().x(), 0.4);
}

TEST(KinematicsControlTest, ClampsVelocityAndAccelerationLimits) {
    motion::KinematicsControl control(MakeTestModel());

    // Null pointer must be a safe no-op.
    control.ApplyLimits(nullptr);

    proto::KinematicsControlCommand fwd_cmd;
    fwd_cmd.mutable_velocity()->mutable_linear()->set_x(5.0);
    fwd_cmd.mutable_velocity()->mutable_angular()->set_z(3.0);
    fwd_cmd.mutable_acceleration()->mutable_linear()->set_x(4.0);
    fwd_cmd.mutable_acceleration()->mutable_angular()->set_z(-6.0);
    control.ApplyLimits(&fwd_cmd);

    EXPECT_DOUBLE_EQ(fwd_cmd.velocity().linear().x(), 2.0);
    EXPECT_DOUBLE_EQ(fwd_cmd.velocity().angular().z(), 1.5);
    EXPECT_DOUBLE_EQ(fwd_cmd.acceleration().linear().x(), 1.2);
    EXPECT_DOUBLE_EQ(fwd_cmd.acceleration().angular().z(), -2.5);

    proto::KinematicsControlCommand rev_cmd;
    rev_cmd.mutable_velocity()->mutable_linear()->set_x(-3.0);
    rev_cmd.mutable_velocity()->mutable_angular()->set_z(-2.5);
    control.ApplyLimits(&rev_cmd);

    EXPECT_DOUBLE_EQ(rev_cmd.velocity().linear().x(), -0.8);
    EXPECT_DOUBLE_EQ(rev_cmd.velocity().angular().z(), -1.5);
}

}  // namespace
}  // namespace autonomy::vehicle
