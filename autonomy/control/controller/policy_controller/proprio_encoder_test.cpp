/*
 * Copyright 2026 The Openbot Authors (duyongquan)
 */

#include "autonomy/control/controller/policy_controller/action/space.hpp"
#include "autonomy/control/controller/policy_controller/config.hpp"
#include "autonomy/control/controller/policy_controller/observation/proprio_encoder.hpp"

#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

namespace autonomy {
namespace control {
namespace controller {
namespace policy_controller {

TEST(JointActionSchemaTest, Go2Defaults) {
    proto::PolicyConfig proto;
    proto.set_name("dreamwaq");
    proto.mutable_observation()->set_proprio(true);
    proto.mutable_action()->set_type(proto::ACTION_SPACE_JOINT);
    proto.mutable_engine()->set_model_path("/dev/null");

    PolicyConfig config;
    std::string error;
    ASSERT_TRUE(PolicyConfig::LoadFromProto(proto, &config, &error)) << error;
    EXPECT_EQ(config.action_schema().type, proto::ACTION_SPACE_JOINT);
    EXPECT_EQ(config.action_schema().action_dimension, 12);
    EXPECT_EQ(config.proto().action().joint().joint_names_size(), 12);
}

TEST(JointActionSpaceTest, ScalesDefaultPose) {
    proto::JointAction joint;
    joint.add_joint_names("FL_hip_joint");
    joint.add_default_pos(0.1f);
    joint.set_action_scale(0.25f);
    std::vector<float> raw = {0.4f};
    automsgs::msgs::sensor_msgs::JointState command;
    std::string error;
    ASSERT_TRUE(JointActionSpace::Decode(raw, joint, &command, &error)) << error;
    ASSERT_EQ(command.position_size(), 1);
    EXPECT_NEAR(command.position(0), 0.1 + 0.25 * 0.4, 1e-5);
}

TEST(ProprioEncoderTest, DreamWaQLabCurrentAndHistory) {
    ObservationSnapshot snapshot;
    automsgs::msgs::sensor_msgs::JointState joints;
    joints.add_name("FL_hip_joint");
    joints.add_position(0.0);
    snapshot.joint_state =
        std::make_shared<automsgs::msgs::sensor_msgs::JointState>(joints);
    ObservationEncodeContext context;
    context.joint_action.set_num_obs(45);
    context.joint_action.set_history_steps(5);
    proto::ObservationInput current;
    current.set_name("current_obs");
    current.add_shape(1);
    current.add_shape(45);
    std::vector<float> cur;
    std::string error;
    ASSERT_TRUE(EncodeProprio(snapshot, current, context, &cur, &error))
        << error;
    EXPECT_EQ(cur.size(), 45u);

    proto::ObservationInput history;
    history.set_name("history_obs");
    history.add_shape(1);
    history.add_shape(225);
    std::vector<float> hist;
    ASSERT_TRUE(EncodeProprio(snapshot, history, context, &hist, &error))
        << error;
    EXPECT_EQ(hist.size(), 225u);
}

}  // namespace policy_controller
}  // namespace controller
}  // namespace control
}  // namespace autonomy
