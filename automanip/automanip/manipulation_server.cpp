/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/manipulation_server.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <thread>
#include <vector>

#include "autolink/autolink.hpp"
#include "autolink/node/reader.hpp"
#include "autolink/node/writer.hpp"
#include "autonomy/common/conf_loader.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/constants.hpp"
#include "automanip/motion/execution/joint_trajectory_controller.hpp"
#include "automanip/motion/execution/effort_tracking_controller.hpp"
#include "automanip/motion/execution/loopback_joint_driver.hpp"
#include "automanip/motion/execution/logging_trajectory_controller.hpp"
#include "automanip/common/collision_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/scene/collision_object_helpers.hpp"
#include "automanip/motion/collision/link_collision_geometry.hpp"
#include "automanip/model/link_forward_kinematics.hpp"
#include "automanip/model/manipulation_metrics.hpp"
#include "automanip/motion/kinematics/cached_kinematics.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"
#include "automanip/motion/kinematics/null_kinematics.hpp"
#include "automanip/motion/kinematics/ikfast_kinematics.hpp"
#include "automanip/plugin_ids.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/pipeline/trajectory_validation.hpp"
#include "automanip/dispatch/manipulation_action_server.hpp"
#include "automanip/setup/options_validation.hpp"

#include <automsgs/msgs/control_msgs/joint_jog.pb.h>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/twist_stamped.pb.h>
#include <automsgs/msgs/std_msgs/bool.pb.h>
#include <automsgs/msgs/std_msgs/float64_multi_array.pb.h>
#include <automsgs/msgs/std_msgs/int32.pb.h>
#include <automsgs/msgs/trajectory_msgs/joint_trajectory.pb.h>

#ifdef AUTOMANIP_HAS_KDL
#include "automanip/motion/kinematics/kdl_kinematics.hpp"
#include "automanip/motion/kinematics/trac_ik_kinematics.hpp"
#endif

namespace automanip {

constexpr auto kFeedbackAge = std::chrono::milliseconds(250);

ManipulationServer::ManipulationServer() = default;

ManipulationServer::~ManipulationServer() {
  Stop();
}

bool ManipulationServer::ResolveUrdfPath(std::string* urdf_path) const {
  if (!urdf_path || urdf_path->empty()) {
    return true;
  }
  if (urdf_path->front() == '/' || urdf_path->rfind("file://", 0) == 0) {
    return true;
  }
  const std::string work = ::autonomy::common::AutonomyWorkRoot();
  std::vector<std::string> candidates = {*urdf_path, work + "/" + *urdf_path};
  constexpr char kSharePrefix[] = "share/autonomy/";
  if (urdf_path->rfind(kSharePrefix, 0) == 0) {
    candidates.push_back(work + "/autonomy/" +
                         urdf_path->substr(sizeof(kSharePrefix) - 1));
  }
  for (const auto& candidate : candidates) {
    if (std::filesystem::exists(candidate)) {
      *urdf_path = candidate;
      return true;
    }
  }
  return true;
}

namespace {
bool BuildKinematics(const ManipulationOptions& config,
                     const std::string& urdf_path, const std::string& group,
                     common::KinematicsInterface::SharedPtr& instance,
                     model::SimpleRobotModel* initialize_model) {
  const std::string kin_id =
      config.kinematics_solver().empty() ? "stub" : config.kinematics_solver();
  instance = CreatePlugin<common::KinematicsInterface>(kin_id);
  if (!instance) {
    AERROR << "Unknown kinematics_solver=" << kin_id;
    return false;
  }
  const bool hardware = config.use_joint_trajectory_controller();
  if (hardware) {
    auto solver = instance;
    if (auto cached =
            std::dynamic_pointer_cast<kinematics::CachedKinematics>(solver)) {
      solver = cached->GetUnderlyingSolver();
    }
    if (!solver || dynamic_cast<kinematics::NullKinematics*>(solver.get()) ||
        dynamic_cast<kinematics::IkFastKinematics*>(solver.get())) {
      AERROR << "Hardware requires a working kinematics solver, got " << kin_id;
      return false;
    }
  }
  if (!instance->Init(group, config.base_frame(), config.tip_frame())) {
    return false;
  }
#ifdef AUTOMANIP_HAS_KDL
  auto load_kdl = [&](kinematics::KdlKinematics* kdl) -> bool {
    if (!kdl) {
      return true;
    }
    if (!urdf_path.empty() && !kdl->LoadUrdf(urdf_path)) {
      return false;
    }
    if (initialize_model && !kdl->JointNames().empty()) {
      initialize_model->SetGroupJoints(group, kdl->JointNames());
    }
    return true;
  };
  if (!load_kdl(dynamic_cast<kinematics::KdlKinematics*>(instance.get()))) {
    return false;
  }
  if (auto* cached =
          dynamic_cast<kinematics::CachedKinematics*>(instance.get())) {
    if (!load_kdl(dynamic_cast<kinematics::KdlKinematics*>(
            cached->GetUnderlyingSolver().get()))) {
      return false;
    }
  }
  if (auto* trac =
          dynamic_cast<kinematics::TracIkKinematics*>(instance.get())) {
    if (!urdf_path.empty() && !trac->LoadUrdf(urdf_path)) {
      return false;
    }
  }
#endif

  return true;
}
}  // namespace

bool ManipulationServer::SetupPlugins(const std::string& urdf_path,
                                      const std::string& group) {
  RegisterManipulationPlugins();

  if (!BuildKinematics(options_, urdf_path, group, kinematics_, model_.get()))
    return false;
  const bool hardware = options_.use_joint_trajectory_controller();
  const std::string planner_id =
      options_.planner_id().empty() ? "pilz_ptp" : options_.planner_id();
  planner_ = CreatePlugin<common::PlannerInterface>(planner_id);
  if (!planner_) {
    AERROR << "Unknown planner_id=" << planner_id;
    return false;
  }
  if (!planner_->Init(planner_id)) {
    AERROR << "Planner initialization failed: " << planner_id;
    return false;
  }

  dynamics_ = dynamics::CreateDynamicsSolver(urdf_path, !hardware);
  if (!dynamics_) {
    AWARN << "No dynamics backend available, automatic feedforward disabled";
  } else if (dynamics::HasPinocchioDynamics()) {
    AINFO << "ManipulationServer: Pinocchio dynamics enabled";
  }

  const std::string col_id =
      options_.collision_detector().empty() ? "aabb"
                                            : options_.collision_detector();
  auto detector = CreatePlugin<common::CollisionInterface>(col_id);
  if (!detector || !detector->Init(col_id)) {
    if (col_id != "aabb") {
      AWARN << "Collision detector " << col_id
            << " unavailable, falling back to aabb";
      detector = CreatePlugin<common::CollisionInterface>("aabb");
    }
    if (!detector || !detector->Init("aabb")) {
      AERROR << "Cannot initialize collision detector " << col_id;
      return false;
    }
  }
  {
    if (state_) {
      detector->SetLinkTree(
          std::make_shared<model::LinkForwardKinematicsTree>(state_->GetLinkForwardKinematicsTree()));
    }
    link_shapes_.reset();
    if (!urdf_path.empty()) {
      auto shapes = std::make_shared<collision::LinkCollisionModel>();
      std::string shape_err;
      if (shapes->LoadFromUrdf(urdf_path, &shape_err) &&
          (!hardware || !shapes->empty())) {
        detector->SetLinkCollisionModel(shapes);
        link_shapes_ = shapes;
      } else if (hardware) {
        AERROR << "Hardware collision geometry load failed: " << shape_err;
        return false;
      } else if (!shape_err.empty()) {
        AWARN << "LinkCollisionModel: " << shape_err;
      }
    }
    detector->SetPadding(0.01);  // MoveIt-style default padding
    scene_->SetCollisionDetector(detector);
  }

  execution_ = std::make_unique<execution::TrajectoryExecutionManager>();
  execution_->SetTimingContext([this] { return ExecutionLimits(); });
  if (options_.execution_timeout_seconds() > 0) {
    execution_->SetTimeout(options_.execution_timeout_seconds());
  }

  const std::string ctrl_id = options_.controller_id().empty()
                                  ? "arm_controller"
                                  : options_.controller_id();
  common::ControllerInterface::SharedPtr controller;
  if (options_.use_joint_trajectory_controller()) {
    auto c = std::make_shared<execution::JointTrajectoryController>();
    const std::string traj_topic = options_.trajectory_topic().empty()
                                       ? kJointTrajectoryTopic
                                       : options_.trajectory_topic();
    c->SetTopic(traj_topic);
    c->SetNode(node_);
    if (options_.enable_loopback()) {
      c->SetCommandListener([this](const auto& traj) {
        if (loopback_) loopback_->HandleTrajectory(traj);
      });
      c->SetCancelListener([this] {
        if (loopback_) loopback_->HandleCancel();
      });
    }
    if (!c->Init(ctrl_id)) return false;
    controller = c;
  } else {
    controller = CreatePlugin<common::ControllerInterface>("simple");
    if (!controller || !controller->Init(ctrl_id)) return false;
  }
  execution_->RegisterController(ctrl_id, controller);
  execution_->SetActiveController(ctrl_id);
  const auto arm = model_->GetJointNames(group);
  if (hardware && arm.empty()) {
    AERROR << "Empty hardware joint group " << group;
    return false;
  }
  const auto& grip_id = options_.gripper_controller_id();
  if (!grip_id.empty()) {
    const auto& topic = options_.gripper_trajectory_topic();
    const auto joints = model_->GetJointNames(options_.gripper_group().empty()
                                                  ? "gripper"
                                                  : options_.gripper_group());
    if (!hardware || grip_id == ctrl_id || topic.empty() ||
        topic == (options_.trajectory_topic().empty()
                      ? kJointTrajectoryTopic
                      : options_.trajectory_topic()) ||
        joints.empty() ||
        std::any_of(joints.begin(), joints.end(), [&](const auto& joint) {
          return std::find(arm.begin(), arm.end(), joint) != arm.end();
        })) {
      AERROR << "Gripper requires hardware mode, a distinct controller/topic "
                "and disjoint SRDF joints";
      return false;
    }
    auto grip = std::make_shared<execution::JointTrajectoryController>();
    grip->SetTopic(topic);
    grip->SetNode(node_);
    if (!grip->Init(grip_id)) return false;
    execution_->RegisterController(grip_id, grip);
    execution_->SetHardwareGroups(arm, grip_id, joints);
  } else if (hardware) {
    execution_->SetHardwareGroups(arm, {}, {});
  }

  return true;
}

bool ManipulationServer::Init(const ManipulationOptions& options) {
  options_ = options;
  node_ = autolink::CreateNode("manipulation");
  if (!node_) {
    AERROR << "ManipulationServer: CreateNode failed";
    return false;
  }

  model_ = std::make_shared<model::SimpleRobotModel>();
  std::string urdf_path = options_.robot_description();
  ResolveUrdfPath(&urdf_path);
  urdf_path_ = urdf_path;
  if (!model_->Load(urdf_path, options_.robot_description_semantic())) {
    AERROR << "ManipulationServer: robot model load failed urdf=" << urdf_path;
    return false;
  }
  if (options_.enable_loopback()) {
    options_.set_use_joint_trajectory_controller(true);
    if (options_.controller_id().empty()) {
      options_.set_controller_id("arm_controller");
    }
    if (options_.trajectory_topic().empty()) {
      options_.set_trajectory_topic(kJointTrajectoryTopic);
    }
    if (options_.joint_states_topic().empty()) {
      options_.set_joint_states_topic(kJointStatesTopic);
    }
  }
  const auto conf_error =
      setup::ValidateManipulationOptions(options_, model_.get());
  if (!conf_error.empty()) {
    AERROR << "ManipulationServer: invalid conf: " << conf_error;
    return false;
  }
  if (options_.protocol_version() == 0) {
    options_.set_protocol_version(kProtocolVersion);
  }
  if (options_.use_joint_trajectory_controller() &&
      options_.execution_deviation_tolerance() <= 0) {
    options_.set_execution_deviation_tolerance(0.05);
    AINFO << "Hardware execution_deviation_tolerance defaulted to 0.05";
  }

  const std::string group = options_.planning_group().empty()
                                ? "arm"
                                : options_.planning_group();
  // Prefer SRDF group joints; only fall back when group is missing.
  if (!model_->HasGroup(group) || model_->GetJointNames(group).empty()) {
    if (!model_->AllJoints().empty()) {
      model_->SetGroupJoints(group, model_->AllJoints());
    } else if (!options_.default_joints().empty()) {
      std::vector<std::string> joints(options_.default_joints().begin(),
                                      options_.default_joints().end());
      model_->SetGroupJoints(group, std::move(joints));
    }
  }
  model_->SetGroupChainFrames(group, options_.base_frame(), options_.tip_frame());

  state_ = std::make_shared<model::SimpleRobotState>(model_);
  const bool loaded =
      !urdf_path.empty() && state_->LoadLinkForwardKinematicsTree(urdf_path);
  if (options_.use_joint_trajectory_controller() && !loaded) {
    AERROR << "Hardware requires a valid URDF kinematic tree";
    return false;
  }
  scene_ = std::make_shared<scene::SimplePlanningScene>();
  if (state_) {
    scene_->SetLinkTree(
        std::make_shared<model::LinkForwardKinematicsTree>(state_->GetLinkForwardKinematicsTree()));
  }
  for (const auto& pair : model_->DisabledCollisions()) {
    scene_->SetAllowedCollision(pair.first, pair.second, true);
  }
  scene_monitor_ = std::make_shared<scene::SceneMonitor>();
  scene_monitor_->SetScene(scene_);

  if (!SetupPlugins(urdf_path, group)) {
    return false;
  }

  joint_states_ = std::make_shared<execution::JointStateSubscriber>();
  if (options_.use_joint_trajectory_controller()) {
    auto required = model_->GetJointNames(group);
    if (!options_.gripper_controller_id().empty()) {
      const auto fingers = model_->GetJointNames(
          options_.gripper_group().empty() ? "gripper" : options_.gripper_group());
      required.insert(required.end(), fingers.begin(), fingers.end());
    }
    joint_states_->SetRequiredJoints(std::move(required));
  }
  if (!joint_states_->Init(node_, options_.joint_states_topic()) &&
      (options_.use_joint_trajectory_controller() || options_.enable_servo()))
    return false;
  if (options_.enable_loopback()) {
    loopback_ = std::make_unique<execution::LoopbackJointDriver>();
    const auto joints = model_->GetJointNames(group);
    loopback_->SetJointNames(joints);
    if (const auto* home = model_->GetGroupState(group, "home")) {
      loopback_->SetPositions(home->positions);
    }
    loopback_->SetSink([this](const auto& state) {
      if (joint_states_) joint_states_->Update(state);
    });
    if (!loopback_->Init(node_, options_.trajectory_topic(),
                         options_.joint_states_topic())) {
      return false;
    }
    loopback_->Start();
    AINFO << "Loopback joint driver enabled (fake hardware)";
  }
  ready_writer_ =
      node_->CreateWriter<automsgs::msgs::std_msgs::Bool>(kReadyTopic);
  joint_states_->SetCallback(
      [this](const automsgs::msgs::sensor_msgs::JointState&) {
        PublishReady(IsHardwareReady());
      });
  PublishReady(IsHardwareReady());
  if (options_.enable_scene_monitor() ||
      options_.use_joint_trajectory_controller()) {
    scene_monitor_->SetJointStateSubscriber(
        joint_states_, options_.use_joint_trajectory_controller());
  }

  pipeline_ = std::make_unique<planner::PlanningPipeline>();
  if (!pipeline_->Init(options_)) {
    return false;
  }
  pipeline_->SetPlanner(planner_);
  pipelines_.clear();
  for (const auto& spec : options_.pipelines()) {
    if (spec.id().empty() || spec.id() == pipeline_->Id()) continue;
    auto extra_options = options_;
    extra_options.set_pipeline_id(spec.id());
    if (!spec.planner_id().empty()) extra_options.set_planner_id(spec.planner_id());
    extra_options.clear_adapters();
    for (const auto& adapter : spec.adapters()) extra_options.add_adapters(adapter);
    auto extra = std::make_unique<planner::PlanningPipeline>();
    if (!extra->Init(extra_options)) {
      AWARN << "Skipping named pipeline " << spec.id() << " (adapters)";
      continue;
    }
    const std::string extra_planner_id =
        extra_options.planner_id().empty()
            ? (options_.planner_id().empty() ? "pilz_ptp"
                                             : options_.planner_id())
            : extra_options.planner_id();
    auto extra_planner = CreatePlugin<common::PlannerInterface>(extra_planner_id);
    if (!extra_planner || !extra_planner->Init(extra_planner_id)) {
      AWARN << "Skipping named pipeline " << spec.id()
            << " planner=" << extra_planner_id;
      continue;
    }
    extra->SetPlanner(extra_planner);
    pipelines_[spec.id()] = std::move(extra);
  }
  if (node_) {
    display_path_writer_ =
        node_->CreateWriter<automsgs::msgs::trajectory_msgs::JointTrajectory>(
            kDisplayMotionPathTopic);
    if (display_path_writer_) {
      AINFO << "DisplayMotionPath JointTrajectory on " << kDisplayMotionPathTopic;
    }
  }

  auto add_cap = [this](const std::string& id) {
    auto cap = CreatePlugin<dispatch::Capability>(id);
    if (!cap || !cap->Init(this)) {
      return false;
    }
    capabilities_[cap->Name()] = std::move(cap);
    return true;
  };
  RegisterManipulationPlugins();
  if (!add_cap("plan") || !add_cap("execute") || !add_cap("plan_and_execute") ||
      !add_cap("cartesian_path") || !add_cap("fk_ik") ||
      !add_cap("get_planning_scene") || !add_cap("apply_planning_scene") ||
      !add_cap("state_validation") || !add_cap("query_planners") ||
      !add_cap("clear_octomap") || !add_cap("clear_scene") ||
      !add_cap("validate_trajectory") || !add_cap("get_urdf") ||
      !add_cap("save_load_geometry") || !add_cap("get_dynamics")) {
    AERROR << "ManipulationServer: capability init failed";
    return false;
  }

  if (execution_ && joint_states_) {
    if (options_.use_joint_trajectory_controller()) {
      execution_->SetFeedback(
          [this](std::chrono::steady_clock::time_point since) {
            return joint_states_->GetStateSince(since);
          },
          options_.goal_joint_tolerance() > 0 ? options_.goal_joint_tolerance()
                                              : 0.01,
          kFeedbackAge);
    } else {
      execution_->SetStateProvider(
          [this]() { return joint_states_->GetLatestJointState(); });
    }
    if (options_.execution_deviation_tolerance() > 0) {
      execution_->SetDeviationTolerance(options_.execution_deviation_tolerance());
    }
    if (options_.execution_effort_tolerance() > 0) {
      execution_->SetEffortTrackingTolerance(options_.execution_effort_tolerance());
    }
    execution_->SetDeviationHook(
        [](const automsgs::msgs::sensor_msgs::JointState& desired, const automsgs::msgs::sensor_msgs::JointState& actual) {
          AWARN << "TrajectoryExecutionManager deviation desired_dof="
                << desired.position_size()
                << " actual_dof=" << actual.position_size()
                << " desired_effort=" << desired.effort_size()
                << " actual_effort=" << actual.effort_size();
        });
    if (scene_) {
      execution_->SetSceneValidityChecker(
          [scene = scene_](const auto& q) { return scene->IsStateValid(q); },
          [scene = scene_] { return scene->CollisionRevision(); });
    }
    execution_->SetEffortFeedforwardHook(
        [this](const automsgs::msgs::sensor_msgs::JointState& commanded) {
          double l1 = 0.0;
          for (double e : commanded.effort()) {
            l1 += std::abs(e);
          }
          AINFO << "effort feedforward joints=" << commanded.effort_size()
                << " l1=" << l1;
          if (!effort_tracker_) {
            return;
          }
          effort_tracker_->SetDesired(commanded);
          effort_tracker_->Publish();
        });
    if (node_) {
      effort_command_writer_ =
          node_->CreateWriter<automsgs::msgs::std_msgs::Float64MultiArray>(
              kEffortCommandTopic);
      if (effort_command_writer_) {
        AINFO << "Effort command Float64MultiArray on " << kEffortCommandTopic;
      }
      effort_tracker_ = std::make_unique<execution::EffortTrackingController>();
      effort_tracker_->SetProportionalGain(options_.effort_tracking_proportional_gain());
      effort_tracker_->SetMaxAbsEffort(options_.maximum_effort_command());
      effort_tracker_->SetStateProvider(
          [this]() { return joint_states_->GetLatestJointState(); });
      effort_tracker_->SetCommandPublisher(
          [this](const std::vector<double>& cmd) {
            if (!effort_command_writer_) {
              return;
            }
            automsgs::msgs::std_msgs::Float64MultiArray msg;
            for (double e : cmd) {
              msg.add_data(e);
            }
            effort_command_writer_->Write(msg);
          });
      AINFO << "EffortTrackingController kp=" << options_.effort_tracking_proportional_gain()
            << " max=" << options_.maximum_effort_command();
    }
  }

  if (options_.enable_servo()) {
    servo_ = std::make_shared<servo::DampedLeastSquaresCartesianServo>();
    servo_->SetKinematics(kinematics_);
    servo_->SetScene(scene_);
    servo_->SetModel(model_);
    automsgs::msgs::sensor_msgs::JointState zero;
    const auto joint_names = model_->GetJointNames(group);
    SetJointState(&zero, joint_names,
                  std::vector<double>(joint_names.size(), 0.0));
    servo_->SetState(zero);
    if (!servo_->Init()) return false;
    servo_node_ = std::make_unique<servo::CartesianServoNode>();
    servo_node_->SetServo(servo_);
    servo_publisher_ =
        std::make_shared<execution::JointTrajectoryController>();
    servo_publisher_->SetNode(node_);
    servo_publisher_->SetTopic(kServoJointCommandTopic);
    if (!servo_publisher_->Init("servo")) return false;
    servo_node_->SetCommandPublisher(
        [this](const automsgs::msgs::sensor_msgs::JointState& cmd) {
          if (!servo_publisher_ || execution_->IsExecuting()) {
            return;
          }
          automsgs::msgs::trajectory_msgs::JointTrajectory traj;
          AddTrajectoryPoint(&traj, cmd, 0.01);
          servo_publisher_->FollowJointTrajectory(traj);
        });
    servo_node_->SetWatchdog(
        [this, joint_names]() {
          if (execution_->IsExecuting()) return false;
          const auto sample = joint_states_->GetStateSince(
              std::chrono::steady_clock::now() - kFeedbackAge);
          const auto positions = GroupPositions(sample, joint_names);
          if (positions.position_size() == 0) return false;
          servo_->SetState(positions);
          return true;
        },
        [this]() { servo_publisher_->Cancel(); });
    if (node_) {
      servo_twist_reader_ =
          node_->CreateReader<automsgs::msgs::geometry_msgs::TwistStamped>(
              kServoTwistCommandTopic,
              [this](const std::shared_ptr<
                         automsgs::msgs::geometry_msgs::TwistStamped>& msg) {
                if (!msg || !servo_node_) {
                  return;
                }
                servo_node_->SetCommand(msg->twist());
              });
      if (servo_twist_reader_) {
        AINFO << "CartesianServo automsgs::msgs::geometry_msgs::TwistStamped on " << kServoTwistCommandTopic;
      }

      servo_pose_reader_ =
          node_->CreateReader<automsgs::msgs::geometry_msgs::PoseStamped>(
              kServoPoseCommandTopic,
              [this](const std::shared_ptr<
                         automsgs::msgs::geometry_msgs::PoseStamped>& msg) {
                if (!msg || !servo_node_) {
                  return;
                }
                servo_node_->SetPose(*msg);
              });
      if (servo_pose_reader_) {
        AINFO << "CartesianServo automsgs::msgs::geometry_msgs::PoseStamped on " << kServoPoseCommandTopic;
      }

      servo_jog_reader_ =
          node_->CreateReader<automsgs::msgs::control_msgs::JointJog>(
              kServoJointJogCommandTopic,
              [this](const std::shared_ptr<
                         automsgs::msgs::control_msgs::JointJog>& msg) {
                if (!msg || !servo_node_) {
                  return;
                }
                automsgs::msgs::control_msgs::JointJog jog = *msg;
                // Displacements (m/rad) treated as one-shot Δq / dt when
                // velocities empty (MoveIt automsgs::msgs::control_msgs::JointJog often fills one of them).
                if (jog.velocities_size() == 0 &&
                    jog.displacements_size() > 0) {
                  const double dt =
                      jog.duration() > 1e-6 ? jog.duration() : 0.01;
                  jog.clear_velocities();
                  for (double d : jog.displacements()) {
                    jog.add_velocities(d / dt);
                  }
                }
                servo_node_->SetJointJog(jog);
              });
      if (servo_jog_reader_) {
        AINFO << "CartesianServo automsgs::msgs::control_msgs::JointJog on " << kServoJointJogCommandTopic;
      }

      servo_cmd_type_reader_ =
          node_->CreateReader<automsgs::msgs::std_msgs::Int32>(
              kServoCommandTypeTopic,
              [this](const std::shared_ptr<automsgs::msgs::std_msgs::Int32>&
                         msg) {
                if (!msg || !servo_node_) {
                  return;
                }
                switch (msg->data()) {
                  case 1:
                    servo_node_->SetCommandType(servo::CommandType::kJointJog);
                    break;
                  case 2:
                    servo_node_->SetCommandType(servo::CommandType::kPose);
                    break;
                  case 0:
                  default:
                    servo_node_->SetCommandType(servo::CommandType::kTwist);
                    break;
                }
              });
      if (servo_cmd_type_reader_) {
        AINFO << "CartesianServo CommandType Int32 on " << kServoCommandTypeTopic;
      }

      servo_status_writer_ =
          node_->CreateWriter<automsgs::msgs::std_msgs::Int32>(
              kServoStatusTopic);
      if (servo_status_writer_) {
        servo_node_->SetStatusPublisher(
            [this](servo::CartesianServoStatus st) {
              if (!servo_status_writer_) {
                return;
              }
              automsgs::msgs::std_msgs::Int32 msg;
              msg.set_data(static_cast<int32_t>(st));
              servo_status_writer_->Write(msg);
            });
        AINFO << "CartesianServo status Int32 on " << kServoStatusTopic;
      }
    }
  }

  if (options_.occupancy_from_point_cloud() && scene_monitor_ && node_) {
    occupancy_monitor_ = std::make_unique<scene::OccupancyMapMonitor>();
    occupancy_monitor_->SetSceneMonitor(scene_monitor_);
    occupancy_monitor_->SetRobotModel(model_);
    if (options_.occupancy_self_filter_padding() > 0) {
      occupancy_monitor_->SetSelfFilterPadding(
          options_.occupancy_self_filter_padding());
    }
    const std::string cloud = options_.occupancy_point_cloud_topic().empty()
                                  ? kPointCloudTopic
                                  : options_.occupancy_point_cloud_topic();
    occupancy_monitor_->Start(node_, cloud, kOctomapTopic);
    AINFO << "OccupancyMapMonitor cloud=" << cloud;
  }

  action_server_ = std::make_unique<dispatch::ManipulationActionServer>(this);
  const std::string action_name = options_.action_name().empty()
                                      ? kManipulationAction
                                      : options_.action_name();
  if (!action_server_->Init(node_, action_name)) {
    AERROR << "ManipulationServer: action server init failed";
    return false;
  }

  AINFO << "ManipulationServer ready group=" << group
        << " kinematics=" << options_.kinematics_solver()
        << " planner=" << options_.planner_id();
  return true;
}

bool ManipulationServer::Start() {
  running_ = true;
  if (servo_node_) {
    servo_node_->Start();
  }
  return true;
}

void ManipulationServer::Stop() {
  running_ = false;
  CancelExecution();
  if (loopback_) loopback_->Stop();
  loopback_.reset();
  ready_writer_.reset();
  if (action_server_) action_server_->Shutdown();
  if (servo_node_) {
    servo_node_->Stop();
  }
  servo_twist_reader_.reset();
  servo_pose_reader_.reset();
  servo_jog_reader_.reset();
  servo_cmd_type_reader_.reset();
  servo_status_writer_.reset();
  effort_command_writer_.reset();
  if (effort_tracker_) {
    effort_tracker_->Clear();
  }
  effort_tracker_.reset();
  if (occupancy_monitor_) {
    occupancy_monitor_->Stop();
  }
}

::automanip::proto::MotionPlanResponse ManipulationServer::Plan(
    const planner::MotionPlanRequest& request) {
  std::lock_guard<std::mutex> lock(planning_mutex_);
  auto response = PlanOnScene(request, scene_, options_, false);
  if (response.success() || !request.look_around) return response;
  const std::uint32_t attempts =
      std::max<std::uint32_t>(1, request.look_around_attempts);
  for (std::uint32_t i = 0; i < attempts; ++i) {
    bool swept = false;
    if (request.look_around_sweep) {
      swept = request.look_around_sweep();
    } else if (request.pb.look_poses_size() && kinematics_ && scene_) {
      planner::MotionPlanRequest look = request;
      look.kinematics = kinematics_;
      look.scene = scene_;
      look.model = model_;
      look.link_tree = scene_->GetLinkTree();
      automsgs::msgs::sensor_msgs::JointState seed = scene_->GetCurrentState();
      const auto& pose =
          request.pb.look_poses(static_cast<int>(i % request.pb.look_poses_size()));
      automsgs::msgs::sensor_msgs::JointState ik;
      if (kinematics::SearchValidIK(look, pose, seed, 0.05, &ik) ==
          ErrorCode::SUCCESS) {
        scene_->SetCurrentState(ik);
        swept = true;
      }
    } else if (scene_ && joint_states_) {
      scene_->SetCurrentState(joint_states_->GetStateSince(
          std::chrono::steady_clock::now() - kFeedbackAge));
      swept = true;
    }
    if (!swept) break;
    response = PlanOnScene(request, scene_, options_, false);
    if (response.success()) return response;
  }
  return response;
}

planner::TaskPlan ManipulationServer::PlanBest(
    const planner::MotionPlanRequest& request,
    const std::vector<std::string>& planner_ids, double timeout_seconds,
    const std::function<bool()>& interrupted, bool first_success) {
  if (!scene_ || !joint_states_ || !model_ || !pipeline_) {
    planner::TaskPlan failure;
    failure.code = ErrorCode::INVALID_PLANNING_SCENE;
    failure.error = "Parallel planner is not initialized";
    return failure;
  }
  const auto started = std::chrono::steady_clock::now();
  const auto generation = cancel_generation_.load();
  const auto config = options();
  auto frozen = scene_->Snapshot();
  if (config.use_joint_trajectory_controller()) {
    frozen->SetCurrentState(joint_states_->GetStateSince(
        std::chrono::steady_clock::now() - kFeedbackAge));
  }
  const double budget =
      timeout_seconds -
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started)
          .count();
  if (timeout_seconds > 0 && budget <= 0) {
    planner::TaskPlan failure;
    failure.code = ErrorCode::TIMED_OUT;
    failure.error = "Deadline exceeded acquiring planning snapshot";
    return failure;
  }
  return planner::PlanParallel(
      request, planner_ids, *frozen,
      [this, &config](const auto& req, const auto& branch) {
        return PlanOnScene(req, branch, config, true);
      },
      budget,
      [&] {
        return generation != cancel_generation_.load() ||
               (interrupted && interrupted());
      },
      first_success);
}

planner::TaskPlan ManipulationServer::PlanTask(
    const std::vector<planner::TaskStage>& stages, double timeout_seconds,
    const std::function<bool()>& interrupted) {
  return PlanTaskOnScene(stages, scene_ ? scene_->Snapshot() : nullptr,
                         timeout_seconds, interrupted);
}

planner::TaskPlan ManipulationServer::PlanPickPlace(
    const planner::PickPlaceRequest& request, double timeout_seconds,
    const std::function<bool()>& interrupted) {
  std::vector<planner::TaskStage> stages;
  return PreparePickPlace(request, timeout_seconds, interrupted,
                          scene_ ? scene_->Snapshot() : nullptr, stages);
}

planner::TaskPlan ManipulationServer::PreparePickPlace(
    const planner::PickPlaceRequest& request, double timeout_seconds,
    const std::function<bool()>& interrupted,
    const std::shared_ptr<scene::SimplePlanningScene>& initial,
    std::vector<planner::TaskStage>& stages) {
  planner::TaskPlan failure;
  const auto config = options();
  const auto tree = initial ? initial->GetLinkTree() : nullptr;
  if (!model_ || !tree || tree->RootLinkName().empty() ||
      (!config.base_frame().empty() &&
       tree->RootLinkName() != config.base_frame())) {
    failure.code = ErrorCode::INVALID_PLANNING_SCENE;
    failure.error =
        "Pick and place requires a model rooted at the planning base";
    return failure;
  }
  const auto& group = request.motion.pb.group();
  if (!group.empty() &&
      group !=
          (config.planning_group().empty() ? "arm" : config.planning_group())) {
    failure.code = ErrorCode::INVALID_GROUP_NAME;
    failure.error =
        "Pick and place requires the configured tip's planning group";
    return failure;
  }
  if (request.gripper) {
    const auto& grip = *request.gripper;
    const auto configured =
        config.gripper_group().empty() ? "gripper" : config.gripper_group();
    const auto arm = model_->GetJointNames(
        config.planning_group().empty() ? "arm" : config.planning_group());
    const auto fingers = model_->GetJointNames(configured);
    if (grip.group != configured || fingers.empty() ||
        !std::is_permutation(fingers.begin(), fingers.end(),
                             grip.open.name().begin(),
                             grip.open.name().end()) ||
        std::any_of(fingers.begin(), fingers.end(), [&](const auto& name) {
          return std::find(arm.begin(), arm.end(), name) != arm.end();
        })) {
      failure.code = ErrorCode::INVALID_GROUP_NAME;
      failure.error = "Expected the complete, disjoint gripper joint group";
      return failure;
    }
  }
  failure.code = planner::BuildPickPlaceStages(request, *initial,
                                               config.tip_frame(), &stages);
  if (failure.code != ErrorCode::SUCCESS) {
    failure.error = "Invalid pick and place request: " +
                    std::string(ErrorCodeName(failure.code));
    return failure;
  }
  return PlanTaskOnScene(stages, initial, timeout_seconds, interrupted);
}

ErrorCode ManipulationServer::PlanAndExecutePickPlace(
    const planner::PickPlaceRequest& request, double planning_timeout_seconds,
    const ConfirmGrasp& confirm, const std::function<bool()>& interrupted) {
  const auto generation = cancel_generation_.load();
  const auto stop = [&] {
    return !running_ || generation != cancel_generation_.load() ||
           (interrupted && interrupted());
  };
  const auto config = options();
  if (!request.gripper || !confirm || request.motion.pb.has_start_state())
    return ErrorCode::INVALID_GOAL_CONSTRAINTS;
  if (!running_ || !execution_ || !scene_ ||
      !config.use_joint_trajectory_controller() ||
      config.gripper_controller_id().empty())
    return ErrorCode::CONTROL_FAILED;
  if (stop()) return ErrorCode::PREEMPTED;

  const auto initial = scene_->Snapshot();
  auto revision = initial->CollisionRevision();
  std::vector<planner::TaskStage> stages;
  auto plan = PreparePickPlace(request, planning_timeout_seconds, stop, initial,
                               stages);
  if (plan.code != ErrorCode::SUCCESS) return plan.code;
  const auto invalidated =
      ErrorCode::MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE;
  if (scene_->CollisionRevision() != revision) return invalidated;
  automsgs::msgs::moveit_msgs::AttachedCollisionObject payload;
  payload.mutable_object()->set_id(request.object_id);
  payload.set_link_name(config.tip_frame());
  for (const auto& name : request.touch_links) payload.add_touch_links(name);

  // ExecuteSequence serializes preparation, collision checks and arrival.
  std::shared_ptr<scene::SimplePlanningScene> view;
  std::vector<execution::TrajectoryExecutionManager::SequenceStep> steps;
  for (std::size_t i = 0; i < stages.size(); ++i) {
    auto& step = steps.emplace_back();
    step.path.Swap(plan.stages[i].mutable_trajectory());
    step.prepare = [&, i](auto& path) {
      view = scene_->Snapshot();
      if (view->CollisionRevision() != revision) return invalidated;
      auto measured = stages[i].alternatives[plan.choices[i]];
      measured.dynamics = dynamics_;
      measured.scene = view;
      const bool required = measured.RequiresEffortCheck();
      std::string error;
      if (required &&
          !trajectory::ValidateEffortLimits(path, measured, &error)) {
        AERROR << "Pick/place effort check at stage " << i + 1 << ": " << error;
        return ErrorCode::INVALID_MOTION_PLAN;
      }
      if (!ApplyFeedforward(path, &measured) && required)
        return ErrorCode::CONTROL_FAILED;
      for (const auto& pair : stages[i].temporary_contacts)
        view->SetAllowedCollision(pair.first, pair.second, true);
      return ErrorCode::SUCCESS;
    };
    step.scene = [&, i](const auto& q) {
      if (!view || scene_->CollisionRevision() != revision) return false;
      const auto full = WithOtherJointPositions(q, scene_->GetCurrentState());
      // While closing or opening, the arm must stay at the preceding tip pose.
      if (!stages[i].attach.empty() || !stages[i].detach.empty()) {
        if (!i) return false;
        const auto& prior = stages[i - 1].alternatives[plan.choices[i - 1]];
        automsgs::msgs::geometry_msgs::Pose tip;
        if (!initial->GetLinkTree()->GetLinkPose(full, config.tip_frame(),
                                                 &tip) ||
            !kinematics::PoseWithinTolerance(prior, tip, prior.pb.goal_pose()))
          return false;
      }
      return view->IsStateValid(full);
    };
    step.arrived = [&, i](const auto& actual) {
      const auto& stage = stages[i];
      const auto& motion = stage.alternatives[plan.choices[i]];
      if (scene_->CollisionRevision() != revision) return invalidated;
      if (!stage.goal_link.empty()) {
        automsgs::msgs::geometry_msgs::Pose pose;
        if (!initial->GetLinkTree()->GetLinkPose(actual, stage.goal_link,
                                                 &pose) ||
            !kinematics::PoseWithinTolerance(motion, pose,
                                             motion.pb.goal_pose()))
          return ErrorCode::CONTROL_FAILED;
      }
      if (!stage.attach.empty() || !stage.detach.empty()) {
        const bool holding = !stage.attach.empty();
        try {
          if (!confirm(holding, actual)) return ErrorCode::CONTROL_FAILED;
        } catch (...) {
          AERROR << "Gripper confirmation failed";
          return ErrorCode::CONTROL_FAILED;
        }
        if (!scene_->TransferObject(payload, holding, actual, revision))
          return invalidated;
        ++revision;
        if (stage.release_pose) {
          const auto world = scene_->GetCollisionObjects();
          const auto found = std::find_if(
              world.begin(), world.end(),
              [&](const auto& item) { return item.id() == request.object_id; });
          if (found == world.end() ||
              !kinematics::PoseWithinTolerance(
                  motion, scene::GetObjectPose(*found), *stage.release_pose))
            return ErrorCode::CONTROL_FAILED;
        }
      }
      if (i + 1 == stages.size() && !scene_->IsStateValid(actual))
        return invalidated;
      return scene_->CollisionRevision() == revision ? ErrorCode::SUCCESS
                                                     : invalidated;
    };
  }
  return execution_->ExecuteSequence(steps, stop);
}

planner::TaskPlan ManipulationServer::PlanTaskOnScene(
    const std::vector<planner::TaskStage>& stages,
    const std::shared_ptr<scene::SimplePlanningScene>& initial,
    double timeout_seconds, const std::function<bool()>& interrupted) {
  if (!initial || !joint_states_) {
    planner::TaskPlan failure;
    failure.code = ErrorCode::INVALID_PLANNING_SCENE;
    failure.error = "Task planner is not initialized";
    return failure;
  }
  if (options().use_joint_trajectory_controller()) {
    initial->SetCurrentState(joint_states_->GetStateSince(
        std::chrono::steady_clock::now() - kFeedbackAge));
  }
  return planner::PlanStages(stages, *initial, [this](const auto& req, const auto& branch) {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    return PlanOnScene(req, branch, options_, false);
  }, timeout_seconds, interrupted);
}

proto::MotionPlanResponse ManipulationServer::PlanOnScene(
    const planner::MotionPlanRequest& request,
    const std::shared_ptr<scene::SimplePlanningScene>& source,
    const ManipulationOptions& config, bool independent) {
  const auto attempt_start = std::chrono::steady_clock::now();
  metrics::ManipulationMetrics::Instance().RecordPlanAttemptStart();
  auto fail = [&](ErrorCode code, const std::string& message,
                  const std::string& detail = {}) {
    ::automanip::proto::MotionPlanResponse result;
    result.set_error_code(code);
    result.set_error(message);
    if (!detail.empty()) result.set_detail(detail);
    result.set_protocol_version(kProtocolVersion);
    const auto pid = request.pb.pipeline_id().empty()
                         ? (config.pipeline_id().empty() ? "manipulation"
                                                         : config.pipeline_id())
                         : request.pb.pipeline_id();
    result.set_pipeline_id(pid);
    metrics::ManipulationMetrics::Instance().RecordPlanAttemptEnd(false);
    return result;
  };
  if (!source || (!independent && (!pipeline_ || !planner_))) {
    return fail(ErrorCode::PLANNING_FAILED, "No planning pipeline");
  }
  planner::MotionPlanRequest req = request;
  {
    std::lock_guard<std::mutex> frames(frames_mutex_);
    for (const auto& [frame, pose] : frame_poses_) {
      if (!req.frame_poses.count(frame)) req.frame_poses[frame] = pose;
    }
  }
  if (req.pb.group().empty()) {
    req.pb.set_group(config.planning_group().empty() ? "arm"
                                                     : config.planning_group());
  }
  if (!model_ || !model_->HasGroup(req.pb.group())) {
    return fail(ErrorCode::INVALID_GROUP_NAME, "Unknown planning group");
  }
  if (req.pb.planner_id().empty()) {
    req.pb.set_planner_id(config.planner_id());
  }
  if (!std::isfinite(req.pb.planning_time()) || req.pb.planning_time() < 0)
    return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS, "Invalid planning time");
  if (req.pb.planning_time() == 0.0 &&
      config.planning_time_milliseconds() > 0) {
    req.pb.set_planning_time(
        static_cast<double>(config.planning_time_milliseconds()) / 1000.0);
  }
  if (req.pb.max_attempts() < 0)
    return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                "Invalid planning attempt count");
  if (req.pb.max_attempts() == 0 && config.max_planning_attempts() > 0) {
    req.pb.set_max_attempts(static_cast<int>(config.max_planning_attempts()));
  }
  if (config.max_velocity() > 0) {
    req.pb.set_max_velocity(config.max_velocity());
  }
  if (config.max_acceleration() > 0) {
    req.pb.set_max_acceleration(config.max_acceleration());
  }
  if (config.goal_joint_tolerance() > 0) {
    req.pb.set_goal_joint_tolerance(config.goal_joint_tolerance());
  }
  if (config.goal_orientation_tolerance() > 0) {
    req.pb.set_goal_orientation_tolerance(config.goal_orientation_tolerance());
  }
  if (config.goal_position_tolerance() > 0) {
    req.pb.set_goal_position_tolerance(config.goal_position_tolerance());
  }
  if (config.max_translational_velocity() > 0 ||
      config.max_rotational_velocity() > 0) {
    req.pb.mutable_cartesian_limits()->set_configured(true);
    if (config.max_translational_velocity() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_velocity(
          config.max_translational_velocity());
    }
    if (config.max_translational_acceleration() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_acceleration(
          config.max_translational_acceleration());
    }
    if (config.max_translational_deceleration() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_deceleration(
          config.max_translational_deceleration());
    } else if (config.max_translational_acceleration() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_deceleration(
          config.max_translational_acceleration());
    }
    if (config.max_rotational_velocity() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_rotational_velocity(
          config.max_rotational_velocity());
    }
  }
  req.scene = source->Snapshot();
  if (independent) {
    const auto group =
        config.planning_group().empty() ? "arm" : config.planning_group();
    if (!BuildKinematics(config, urdf_path_, group, req.kinematics, nullptr))
      return fail(ErrorCode::PLANNING_FAILED,
                  "Cannot initialize pipeline kinematics");
  } else {
    req.kinematics = kinematics_;
  }
  req.dynamics = dynamics_;
  req.model = model_;
  req.link_shapes = link_shapes_;
  if (state_) {
    req.link_tree = std::make_shared<model::LinkForwardKinematicsTree>(
        state_->GetLinkForwardKinematicsTree());
  } else if (model_ &&
             !model_->GetLinkForwardKinematicsTree().LinkNames().empty()) {
    req.link_tree = std::make_shared<model::LinkForwardKinematicsTree>(
        model_->GetLinkForwardKinematicsTree());
  }

  const auto joints = model_->GetJointNames(req.pb.group());
  if (joints.empty())
    return fail(ErrorCode::INVALID_GROUP_NAME, "Empty planning group");
  auto* start = req.pb.mutable_start_state();
  if (!start->position_size() && !start->name_size()) {
    *start = config.use_joint_trajectory_controller()
                 ? joint_states_->GetStateSince(
                       std::chrono::steady_clock::now() - kFeedbackAge)
                 : req.scene->GetCurrentState();
    if (!start->position_size()) {
      return fail(ErrorCode::ROBOT_STATE_STALE, "Missing recent joint state");
    }
  }
  // A named start can include joints outside this group. Never write a
  // hypothetical planning start or goal back to the live scene.
  if (!start->name_size() &&
      start->position_size() == static_cast<int>(joints.size())) {
    for (const auto& name : joints) start->add_name(name);
  }
  auto ordered = GroupPositions(*start, joints);
  if (!ordered.position_size()) {
    return fail(ErrorCode::INVALID_ROBOT_STATE,
                "Invalid or incomplete start state");
  }
  start->Swap(&ordered);
  req.scene->SetCurrentState(
      WithOtherJointPositions(*start, req.scene->GetCurrentState()));
  if (req.pb.goal_state().position_size() || req.pb.goal_state().name_size()) {
    auto* goal = req.pb.mutable_goal_state();
    if (!goal->name_size()) {
      for (const auto& name : joints) goal->add_name(name);
    }
    if (!AlignGoalPositions(*start, goal)) {
      return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                  "Invalid or incomplete joint goal");
    }
  }

  common::PlannerInterface::SharedPtr selected;
  if (independent || (!req.pb.planner_id().empty() &&
                      req.pb.planner_id() != config.planner_id())) {
    selected = CreatePlugin<common::PlannerInterface>(req.pb.planner_id());
    if (!selected || !selected->Init(req.pb.planner_id())) {
      return fail(ErrorCode::PLANNING_FAILED,
                  "Unavailable planner: " + req.pb.planner_id());
    }
  } else {
    selected = planner_;
  }

  const auto planner_class = ResolvePluginAlias(req.pb.planner_id());
  bool cartesian_goals = false;
  for (const auto& goal : req.pb.goal_constraints()) {
    if (goal.position_constraints_size() || goal.orientation_constraints_size()) {
      cartesian_goals = true;
      break;
    }
  }
  if (req.pb.goal_constraints_size() && req.pb.has_goal_pose() &&
      !cartesian_goals)
    return fail(ErrorCode::INVALID_GOAL_CONSTRAINTS,
                "Cannot combine a pose goal with joint goal alternatives");
  if (req.pb.has_goal_pose() && !cartesian_goals &&
      planner_class != "CartesianPlanner" &&
      planner_class != "PilzLinPlanner" && planner_class != "PilzCircPlanner" &&
      planner_class != "PilzSequencePlanner") {
    const double budget =
        req.pb.planning_time() > 0 ? req.pb.planning_time() : 5.0;
    const auto started = std::chrono::steady_clock::now();
    automsgs::msgs::sensor_msgs::JointState ik;
    const auto code =
        kinematics::SearchValidIK(req, req.pb.goal_pose(), req.pb.start_state(),
                                  std::min(budget, 0.05), &ik);
    metrics::ManipulationMetrics::Instance().RecordInverseKinematicsAttempt(
        code == ErrorCode::SUCCESS);
    if (code != ErrorCode::SUCCESS) {
      const auto& p = req.pb.goal_pose().position();
      return fail(code,
                  "Pose goal IK failed: " + std::string(ErrorCodeName(code)),
                  "xyz=[" + std::to_string(p.x()) + ", " + std::to_string(p.y()) +
                      ", " + std::to_string(p.z()) + "]");
    }
    const double remaining =
        budget - std::chrono::duration<double>(
                     std::chrono::steady_clock::now() - started)
                     .count();
    if (remaining <= 0) {
      return fail(ErrorCode::TIMED_OUT, "Pose goal exhausted planning time");
    }
    req.pb.set_planning_time(remaining);
    *req.pb.mutable_goal_state() = std::move(ik);
    req.pb.clear_goal_pose();
  }

  if (req.StopRequested())
    return fail(ErrorCode::PREEMPTED, "Pipeline interrupted");
  planner::PlanningPipeline pipeline;
  if (independent) {
    if (!pipeline.Init(config))
      return fail(ErrorCode::PLANNING_FAILED,
                  "Cannot initialize pipeline adapters");
  } else {
    const auto& pipeline_id = req.pb.pipeline_id();
    if (!pipeline_id.empty() && pipeline_id != pipeline_->Id()) {
      const auto named = pipelines_.find(pipeline_id);
      if (named == pipelines_.end() || !named->second) {
        return fail(ErrorCode::PLANNING_FAILED,
                    "Unknown planning pipeline: " + pipeline_id);
      }
      pipeline = *named->second;
      if (request.pb.planner_id().empty() && named->second->GetPlanner()) {
        selected = named->second->GetPlanner();
      }
    } else {
      pipeline = *pipeline_;
    }
  }
  if (independent ||
      (req.pb.trajectory_optimizers_size() && request.pb.planning_time() > 0)) {
    const double left = request.pb.planning_time() -
                        std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - attempt_start)
                            .count();
    if (left <= 0)
      return fail(ErrorCode::TIMED_OUT,
                  "Pipeline initialization exceeded deadline");
    req.pb.set_planning_time(std::min(left, req.pb.planning_time()));
  }
  pipeline.SetPlanner(selected);
  if (req.pb.planning_frame().empty() && !config.base_frame().empty()) {
    req.pb.set_planning_frame(config.base_frame());
  }
  if (!req.display_planned_path && display_path_writer_) {
    req.display_planned_path =
        [writer = display_path_writer_](
            const automsgs::msgs::trajectory_msgs::JointTrajectory& path) {
          writer->Write(path);
        };
  }
  auto response = pipeline.Plan(req);
  response.set_protocol_version(kProtocolVersion);
  if (response.pipeline_id().empty()) {
    response.set_pipeline_id(req.pb.pipeline_id().empty()
                                 ? pipeline.Id()
                                 : req.pb.pipeline_id());
  }
  metrics::ManipulationMetrics::Instance().RecordPlanAttemptEnd(
      response.success());
  return response;
}

planner::MotionPlanRequest ManipulationServer::ExecutionLimits() const {
  const auto config = options();
  planner::MotionPlanRequest limits;
  limits.model = model_;
  if (config.max_velocity() != 0) limits.pb.set_max_velocity(config.max_velocity());
  if (config.max_acceleration() != 0) limits.pb.set_max_acceleration(config.max_acceleration());
  return limits;
}

bool ManipulationServer::IsHardwareReady() const {
  return HardwareReadinessError().empty();
}

std::string ManipulationServer::HardwareReadinessError() const {
  if (!options_.use_joint_trajectory_controller()) return {};
  if (!joint_states_) return "joint_states subscriber missing";
  if (!joint_states_->HasFreshState(kFeedbackAge)) {
    return "joint_states stale or incomplete (need group joints within 250 ms)";
  }
  return {};
}

void ManipulationServer::PublishReady(bool ready) {
  if (!ready_writer_) return;
  automsgs::msgs::std_msgs::Bool msg;
  msg.set_data(ready);
  ready_writer_->Write(msg);
}

ErrorCode ManipulationServer::ExecuteTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
    bool replace, const std::function<bool()>& interrupted,
    std::uint32_t retries,
    const execution::TrajectoryExecutionManager::Replan& replan) {
  if (!execution_) {
    return ErrorCode::CONTROL_FAILED;
  }
  const auto ready_error = HardwareReadinessError();
  if (!ready_error.empty()) {
    AERROR << "Execute refused: " << ready_error;
    return ErrorCode::ROBOT_STATE_STALE;
  }
  if (servo_publisher_) {
    servo_publisher_->Cancel();
    AINFO << "Paused servo commands for trajectory execution";
  }
  automsgs::msgs::trajectory_msgs::JointTrajectory traj = trajectory;
  ApplyFeedforward(traj);
  if (!retries || !replan)
    return execution_->Execute(traj, replace, interrupted);
  return execution_->Execute(traj, replace, interrupted, retries,
                             [&](const auto& state, auto* next) {
                               const auto code = replan(state, next);
                               if (code == ErrorCode::SUCCESS)
                                 ApplyFeedforward(*next);
                               return code;
                             });
}

ErrorCode ManipulationServer::ExecuteTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
    const planner::MotionPlanRequest& request, bool replace,
    const std::function<bool()>& interrupted, std::uint32_t retries,
    const execution::TrajectoryExecutionManager::Replan& replan) {
  if (!request.RequiresEffortCheck() && request.payload_inertias.empty())
    return ExecuteTrajectory(trajectory, replace, interrupted, retries, replan);
  if (!execution_ || !scene_ || !dynamics_) return ErrorCode::CONTROL_FAILED;
  auto prepare = [&](auto& path) {
    auto measured = request;
    measured.dynamics = dynamics_;
    measured.scene = scene_->Snapshot();
    std::string error;
    if (measured.RequiresEffortCheck() &&
        !trajectory::ValidateEffortLimits(path, measured, &error)) {
      AERROR << "Execution effort check failed: " << error;
      return ErrorCode::INVALID_MOTION_PLAN;
    }
    return ApplyFeedforward(path, &measured) ? ErrorCode::SUCCESS
                                             : ErrorCode::CONTROL_FAILED;
  };
  // A replan callback may replace the response owning the original path.
  const auto original = trajectory;
  return execution_->Execute(original, replace, interrupted, retries, replan,
                             prepare);
}

bool ManipulationServer::ApplyFeedforward(
    automsgs::msgs::trajectory_msgs::JointTrajectory& traj,
    const planner::MotionPlanRequest* measured) {
  if (measured && measured->inverse_dynamics_feedforward) {
    std::string error;
    if (trajectory::ApplyInverseDynamics(&traj, *measured, &error)) return true;
    AERROR << error;
    return false;
  }
  const auto config = options();
  const auto arm = model_->GetJointNames(
      config.planning_group().empty() ? "arm" : config.planning_group());
  if (!traj.points_size() || arm.empty() ||
      !std::is_permutation(arm.begin(), arm.end(), traj.joint_names().begin(),
                           traj.joint_names().end()))
    return true;
  if (std::all_of(traj.points().begin(), traj.points().end(),
                  [](const auto& pt) { return pt.effort_size() > 0; }))
    return true;
  planner::MotionPlanRequest current;
  if (!measured) {
    current.dynamics = dynamics_;
    if (scene_) current.scene = scene_->Snapshot();
    measured = &current;
  }
  std::string error;
  if (trajectory::ApplyBiasTorques(&traj, *measured, &error)) return true;
  AWARN << "Automatic feedforward unavailable: " << error;
  return false;
}

bool ManipulationServer::Execute(const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
                                 bool replace) {
  return ExecuteTrajectory(trajectory, replace) == ErrorCode::SUCCESS;
}

void ManipulationServer::CancelExecution() {
  ++cancel_generation_;
  if (execution_) {
    execution_->Cancel();
  }
}

bool ManipulationServer::WaitUntilMotionStopped(
    std::chrono::milliseconds timeout) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (execution_ && execution_->IsExecuting() &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return !execution_ || !execution_->IsExecuting();
}

ManipulationServer::OperatorStatus ManipulationServer::GetOperatorStatus()
    const {
  OperatorStatus status;
  status.ready = IsHardwareReady();
  status.detail = HardwareReadinessError();
  status.executing = execution_ && execution_->IsExecuting();
  status.motion_stopped = !status.executing;
  status.loopback = options_.enable_loopback();
  status.group = options_.planning_group().empty() ? "arm"
                                                   : options_.planning_group();
  status.planner_id = options_.planner_id();
  status.pipeline_id = options_.pipeline_id();
  status.pipelines = PipelineIds();
  status.last_plan_duration_seconds =
      metrics::ManipulationMetrics::Instance().GetLastPlanDurationSeconds();
  if (joint_states_) status.joints = joint_states_->GetLatestJointState();
  if (model_) {
    for (const auto& named : model_->GroupStates()) {
      if (named.group == status.group) status.named_states.push_back(named.name);
    }
  }
  if (scene_) {
    for (const auto& object : scene_->GetCollisionObjects()) {
      status.object_ids.push_back(object.id());
    }
  }
  return status;
}

void ManipulationServer::SetFramePose(
    const std::string& frame, const automsgs::msgs::geometry_msgs::Pose& pose) {
  if (frame.empty()) return;
  std::lock_guard<std::mutex> lock(frames_mutex_);
  frame_poses_[frame] = pose;
}

void ManipulationServer::ClearFramePoses() {
  std::lock_guard<std::mutex> lock(frames_mutex_);
  frame_poses_.clear();
}

planner::PlanningPipeline* ManipulationServer::pipeline() {
  return pipeline_.get();
}

planner::PlanningPipeline* ManipulationServer::pipeline(const std::string& id) {
  if (!pipeline_ || id.empty() || id == pipeline_->Id()) return pipeline_.get();
  const auto named = pipelines_.find(id);
  return named == pipelines_.end() ? nullptr : named->second.get();
}

std::vector<std::string> ManipulationServer::PipelineIds() const {
  std::vector<std::string> ids;
  if (pipeline_) ids.push_back(pipeline_->Id());
  for (const auto& [id, extra] : pipelines_) {
    if (extra) ids.push_back(id);
  }
  return ids;
}

scene::PlanningScene* ManipulationServer::scene() {
  return scene_.get();
}

model::SimpleRobotModel* ManipulationServer::model() {
  return model_.get();
}

common::KinematicsInterface* ManipulationServer::kinematics() {
  return kinematics_.get();
}

dynamics::DynamicsSolver* ManipulationServer::dynamics_solver() {
  return dynamics_.get();
}

scene::SceneMonitor* ManipulationServer::scene_monitor() {
  return scene_monitor_.get();
}

execution::TrajectoryExecutionManager*
ManipulationServer::execution_manager() {
  return execution_.get();
}

dispatch::Capability* ManipulationServer::GetCapability(
    const std::string& name) {
  const auto it = capabilities_.find(name);
  return it == capabilities_.end() ? nullptr : it->second.get();
}

bool ManipulationServer::SetPlannerParams(
    const std::string& planner_id,
    const std::unordered_map<std::string, std::string>& params) {
  std::lock_guard<std::mutex> lock(planning_mutex_);
  const auto it = params.find("planner_id");
  const auto& id = it != params.end() && !it->second.empty() ? it->second : planner_id;
  bool changed = false;
  if (!id.empty()) {
    auto selected = CreatePlugin<common::PlannerInterface>(id);
    if (!selected || !selected->Init(id)) {
      return false;
    }
    planner_ = selected;
    options_.set_planner_id(id);
    if (pipeline_) {
      pipeline_->SetPlanner(selected);
    }
    changed = true;
  }
  for (const auto& kv : params) {
    if (kv.first == "planning_time_milliseconds") {
      options_.set_planning_time_milliseconds(
          static_cast<uint32_t>(std::stoul(kv.second)));
      changed = true;
    } else if (kv.first == "max_velocity") {
      options_.set_max_velocity(std::stod(kv.second));
      changed = true;
    } else if (kv.first == "max_acceleration") {
      options_.set_max_acceleration(std::stod(kv.second));
      changed = true;
    } else if (kv.first == "max_attempts") {
      options_.set_max_planning_attempts(
          static_cast<uint32_t>(std::stoul(kv.second)));
      changed = true;
    }
  }
  return changed;
}

}  // namespace automanip
