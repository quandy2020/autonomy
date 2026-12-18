/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/manipulation_server.hpp"

#include <algorithm>
#include <cmath>
#include <chrono>
#include <filesystem>
#include <vector>

#include "autolink/autolink.hpp"
#include "autolink/node/reader.hpp"
#include "autolink/node/writer.hpp"
#include "autonomy/common/conf_loader.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/constants.hpp"
#include "automanip/motion/execution/joint_trajectory_controller.hpp"
#include "automanip/motion/execution/effort_tracking_controller.hpp"
#include "automanip/motion/execution/logging_trajectory_controller.hpp"
#include "automanip/common/collision_interface.hpp"
#include "automanip/model/joint_state_utilities.hpp"
#include "automanip/motion/collision/link_collision_geometry.hpp"
#include "automanip/model/link_forward_kinematics.hpp"
#include "automanip/model/manipulation_metrics.hpp"
#include "automanip/motion/kinematics/cached_kinematics.hpp"
#include "automanip/motion/kinematics/validated_ik.hpp"
#include "automanip/motion/kinematics/null_kinematics.hpp"
#include "automanip/motion/kinematics/ikfast_kinematics.hpp"
#include "automanip/plugin_ids.hpp"
#include "automanip/motion/scene/simple_planning_scene.hpp"
#include "automanip/dispatch/manipulation_action_server.hpp"

#include <automsgs/msgs/control_msgs/joint_jog.pb.h>
#include <automsgs/msgs/geometry_msgs/pose_stamped.pb.h>
#include <automsgs/msgs/geometry_msgs/twist_stamped.pb.h>
#include <automsgs/msgs/std_msgs/float64_multi_array.pb.h>
#include <automsgs/msgs/std_msgs/int32.pb.h>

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

bool ManipulationServer::SetupPlugins(const std::string& urdf_path,
                                      const std::string& group) {
  RegisterManipulationPlugins();

  const std::string kin_id = options_.kinematics_solver().empty()
                                 ? "stub"
                                 : options_.kinematics_solver();
  kinematics_ = CreatePlugin<common::KinematicsInterface>(kin_id);
  if (!kinematics_) {
    AERROR << "Unknown kinematics_solver=" << kin_id;
    return false;
  }
  const bool hardware = options_.use_joint_trajectory_controller();
  if (hardware) {
    auto solver = kinematics_;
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
  if (!kinematics_->Init(group, options_.base_frame(), options_.tip_frame())) {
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
    if (!kdl->JointNames().empty()) {
      model_->SetGroupJoints(group, kdl->JointNames());
    }
    return true;
  };
  if (!load_kdl(
          dynamic_cast<kinematics::KdlKinematics*>(kinematics_.get()))) {
    return false;
  }
  if (auto* cached =
          dynamic_cast<kinematics::CachedKinematics*>(kinematics_.get())) {
    if (!load_kdl(dynamic_cast<kinematics::KdlKinematics*>(
            cached->GetUnderlyingSolver().get()))) {
      return false;
    }
  }
  if (auto* trac =
          dynamic_cast<kinematics::TracIkKinematics*>(kinematics_.get())) {
    if (!urdf_path.empty() && !trac->LoadUrdf(urdf_path)) {
      return false;
    }
  }
#endif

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
    AERROR << "Cannot initialize collision detector " << col_id;
    return false;
  }
  {
    if (state_) {
      detector->SetLinkTree(
          std::make_shared<model::LinkForwardKinematicsTree>(state_->GetLinkForwardKinematicsTree()));
    }
    if (!urdf_path.empty()) {
      auto shapes = std::make_shared<collision::LinkCollisionModel>();
      std::string shape_err;
      if (shapes->LoadFromUrdf(urdf_path, &shape_err) &&
          (!hardware || !shapes->empty())) {
        detector->SetLinkCollisionModel(shapes);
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
    AERROR << "ManipulationServer: robot model load failed";
    return false;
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

  if (options_.enable_scene_monitor() && scene_monitor_ && node_) {
    occupancy_monitor_ = std::make_unique<scene::OccupancyMapMonitor>();
    occupancy_monitor_->SetSceneMonitor(scene_monitor_);
    occupancy_monitor_->SetRobotModel(model_);
    if (options_.occupancy_self_filter_padding() > 0) {
      occupancy_monitor_->SetSelfFilterPadding(
          options_.occupancy_self_filter_padding());
    }
    occupancy_monitor_->Start(node_, kPointCloudTopic, kOctomapTopic);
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
  return PlanLocked(request, scene_);
}

planner::TaskPlan ManipulationServer::PlanBest(
    const planner::MotionPlanRequest& request,
    const std::vector<std::string>& planner_ids, double timeout_seconds,
    const std::function<bool()>& interrupted) {
  planner::TaskStage stage;
  for (const auto& id : planner_ids) {
    auto& candidate = stage.alternatives.emplace_back(request);
    candidate.pb.set_planner_id(id);
  }
  return PlanTask({stage}, timeout_seconds, interrupted);
}

planner::TaskPlan ManipulationServer::PlanTask(
    const std::vector<planner::TaskStage>& stages, double timeout_seconds,
    const std::function<bool()>& interrupted) {
  if (!scene_ || !joint_states_) {
    planner::TaskPlan failure;
    failure.code = ErrorCode::INVALID_PLANNING_SCENE;
    failure.error = "Task planner is not initialized";
    return failure;
  }
  auto initial = scene_->Snapshot();
  if (options().use_joint_trajectory_controller()) {
    initial->SetCurrentState(joint_states_->GetStateSince(
        std::chrono::steady_clock::now() - kFeedbackAge));
  }
  return planner::PlanStages(stages, *initial, [this](const auto& req, const auto& branch) {
    std::lock_guard<std::mutex> lock(planning_mutex_);
    return PlanLocked(req, branch);
  }, timeout_seconds, interrupted);
}

proto::MotionPlanResponse ManipulationServer::PlanLocked(
    const planner::MotionPlanRequest& request,
    const std::shared_ptr<scene::SimplePlanningScene>& source) {
  metrics::ManipulationMetrics::Instance().RecordPlanAttemptStart();
  auto fail = [](ErrorCode code, const std::string& message) {
    ::automanip::proto::MotionPlanResponse result;
    result.set_error_code(code);
    result.set_error(message);
    metrics::ManipulationMetrics::Instance().RecordPlanAttemptEnd(false);
    return result;
  };
  if (!pipeline_ || !planner_ || !source) {
    return fail(ErrorCode::PLANNING_FAILED, "No planning pipeline");
  }
  planner::MotionPlanRequest req = request;
  if (req.pb.group().empty()) {
    req.pb.set_group(options_.planning_group().empty() ? "arm"
                                                       : options_.planning_group());
  }
  if (!model_ || !model_->HasGroup(req.pb.group())) {
    return fail(ErrorCode::INVALID_GROUP_NAME, "Unknown planning group");
  }
  if (req.pb.planner_id().empty()) {
    req.pb.set_planner_id(options_.planner_id());
  }
  if (req.pb.planning_time() <= 0.0 && options_.planning_time_milliseconds() > 0) {
    req.pb.set_planning_time(static_cast<double>(options_.planning_time_milliseconds()) / 1000.0);
  }
  if (req.pb.max_attempts() <= 0 && options_.max_planning_attempts() > 0) {
    req.pb.set_max_attempts(static_cast<int>(options_.max_planning_attempts()));
  }
  if (options_.max_velocity() > 0) {
    req.pb.set_max_velocity(options_.max_velocity());
  }
  if (options_.max_acceleration() > 0) {
    req.pb.set_max_acceleration(options_.max_acceleration());
  }
  if (options_.goal_joint_tolerance() > 0) {
    req.pb.set_goal_joint_tolerance(options_.goal_joint_tolerance());
  }
  if (options_.goal_orientation_tolerance() > 0) {
    req.pb.set_goal_orientation_tolerance(options_.goal_orientation_tolerance());
  }
  if (options_.goal_position_tolerance() > 0) {
    req.pb.set_goal_position_tolerance(options_.goal_position_tolerance());
  }
  if (options_.max_translational_velocity() > 0 || options_.max_rotational_velocity() > 0) {
    req.pb.mutable_cartesian_limits()->set_configured(true);
    if (options_.max_translational_velocity() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_velocity(options_.max_translational_velocity());
    }
    if (options_.max_translational_acceleration() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_acceleration(options_.max_translational_acceleration());
    }
    if (options_.max_translational_deceleration() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_deceleration(options_.max_translational_deceleration());
    } else if (options_.max_translational_acceleration() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_translational_deceleration(options_.max_translational_acceleration());
    }
    if (options_.max_rotational_velocity() > 0) {
      req.pb.mutable_cartesian_limits()->set_max_rotational_velocity(options_.max_rotational_velocity());
    }
  }
  req.scene = source->Snapshot();
  req.kinematics = kinematics_;
  req.model = model_;
  if (state_) {
    req.link_tree = std::make_shared<model::LinkForwardKinematicsTree>(state_->GetLinkForwardKinematicsTree());
  } else if (model_ && !model_->GetLinkForwardKinematicsTree().LinkNames().empty()) {
    req.link_tree = std::make_shared<model::LinkForwardKinematicsTree>(model_->GetLinkForwardKinematicsTree());
  }

  const auto joints = model_->GetJointNames(req.pb.group());
  if (joints.empty())
    return fail(ErrorCode::INVALID_GROUP_NAME, "Empty planning group");
  auto* start = req.pb.mutable_start_state();
  if (!start->position_size() && !start->name_size()) {
    *start = options_.use_joint_trajectory_controller()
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

  auto selected = planner_;
  if (!req.pb.planner_id().empty() &&
      req.pb.planner_id() != options_.planner_id()) {
    selected = CreatePlugin<common::PlannerInterface>(req.pb.planner_id());
    if (!selected || !selected->Init(req.pb.planner_id())) {
      return fail(ErrorCode::PLANNING_FAILED,
                  "Unavailable planner: " + req.pb.planner_id());
    }
  }

  const auto planner_class = ResolvePluginAlias(req.pb.planner_id());
  if (req.pb.has_goal_pose() && planner_class != "CartesianPlanner" &&
      planner_class != "PilzLinPlanner" && planner_class != "PilzCircPlanner" &&
      planner_class != "PilzSequencePlanner") {
    const double budget = req.pb.planning_time() > 0
                              ? req.pb.planning_time() : 5.0;
    const auto started = std::chrono::steady_clock::now();
    automsgs::msgs::sensor_msgs::JointState ik;
    const auto code = kinematics::SearchValidIK(
        req, req.pb.goal_pose(), req.pb.start_state(),
        std::min(budget, 0.05), &ik);
    metrics::ManipulationMetrics::Instance().RecordInverseKinematicsAttempt(
        code == ErrorCode::SUCCESS);
    if (code != ErrorCode::SUCCESS) {
      return fail(code, "Pose goal IK failed: " + std::string(ErrorCodeName(code)));
    }
    const double remaining = budget - std::chrono::duration<double>(
        std::chrono::steady_clock::now() - started).count();
    if (remaining <= 0) {
      return fail(ErrorCode::TIMED_OUT, "Pose goal exhausted planning time");
    }
    req.pb.set_planning_time(remaining);
    *req.pb.mutable_goal_state() = std::move(ik);
    req.pb.clear_goal_pose();
  }

  auto pipeline = *pipeline_;
  pipeline.SetPlanner(selected);
  auto response = pipeline.Plan(req);
  metrics::ManipulationMetrics::Instance().RecordPlanAttemptEnd(response.success());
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

ErrorCode ManipulationServer::ExecuteTrajectory(
    const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
    bool replace, const std::function<bool()>& interrupted,
    std::uint32_t retries,
    const execution::TrajectoryExecutionManager::Replan& replan) {
  if (!execution_) {
    return ErrorCode::CONTROL_FAILED;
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

void ManipulationServer::ApplyFeedforward(
    automsgs::msgs::trajectory_msgs::JointTrajectory& traj) {
  const auto arm = model_->GetJointNames(
      options_.planning_group().empty() ? "arm" : options_.planning_group());
  if (dynamics_ && traj.points_size() > 0 &&
      std::equal(arm.begin(), arm.end(), traj.joint_names().begin(),
                 traj.joint_names().end())) {
    for (int i = 0; i < traj.points_size(); ++i) {
      auto* pt = traj.mutable_points(i);
      if (pt->effort_size() > 0 || pt->positions_size() == 0) {
        continue;
      }
      std::vector<double> positions(pt->positions().begin(),
                                    pt->positions().end());
      std::vector<double> velocities(pt->velocities().begin(),
                                     pt->velocities().end());
      std::vector<double> tau;
      const bool have_vel =
          pt->velocities_size() == pt->positions_size() &&
          pt->velocities_size() > 0;
      const bool ok =
          have_vel ? dynamics_->GetCoriolisTorques(positions, velocities, &tau)
                   : dynamics_->GetGravityTorques(positions, &tau);
      if (ok && tau.size() == static_cast<std::size_t>(pt->positions_size())) {
        pt->clear_effort();
        for (double e : tau) {
          pt->add_effort(e);
        }
      }
    }
  }
}

bool ManipulationServer::Execute(const automsgs::msgs::trajectory_msgs::JointTrajectory& trajectory,
                                 bool replace) {
  return ExecuteTrajectory(trajectory, replace) == ErrorCode::SUCCESS;
}

void ManipulationServer::CancelExecution() {
  if (execution_) {
    execution_->Cancel();
  }
}

planner::PlanningPipeline* ManipulationServer::pipeline() {
  return pipeline_.get();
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
