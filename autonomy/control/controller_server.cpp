/*
 * Copyright 2025 The Openbot Authors (duyongquan)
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

#include "autonomy/control/controller_server.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <utility>

#include "autolink/node/writer.hpp"
#include "autonomy/common/logging.hpp"
#include "autonomy/common/nav_log.hpp"

#include "autonomy/control/checker/simple_goal_checker.hpp"
#include "autonomy/control/checker/simple_progress_checker.hpp"
#include "autonomy/control/common/controller_exceptions.hpp"
#include "autonomy/control/constants.hpp"
#include "autonomy/control/controller/graceful_controller/controller.hpp"
#include "autonomy/control/controller/mppi_controller/controller.hpp"
#include "autonomy/control/controller/nmpc_controller/controller.hpp"
#include "autonomy/control/controller/pure_pursuit_controller/controller.hpp"
#include "autonomy/control/controller/policy_controller/controller.hpp"
#include "autonomy/control/controller/neupan_controller/controller.hpp"
#include "autonomy/control/controller/sando_controller/sando_controller.hpp"
#include "autonomy/control/proto/controller_options.pb.h"
#include "autonomy/map/costmap_2d/costmap_2d.hpp"
#include "autonomy/map/costmap_2d/utils/geometry_utils.hpp"
#include "autonomy/transform/tf2/utils.h"

namespace autonomy {
namespace control {
namespace {

using Time = automsgs::msgs::builtin_interfaces::Time;

struct PluginSpec {
    std::string id;
    std::string type;
};

const std::unordered_map<std::string, std::string>& ControllerClassAliases() {
    static const std::unordered_map<std::string, std::string> kAliases = {
        {"mppi_controller", "MppiController"},
        {"graceful_controller", "GracefulController"},
        {"regulated_pure_pursuit", "RegulatedPurePursuitController"},
        {"pure_pursuit", "RegulatedPurePursuitController"},
        {"rpp", "RegulatedPurePursuitController"},
        {"nmpc_controller", "NMPCController"},
        {"sando_controller", "SandoController"},
        {"policy_controller", "PolicyController"},
        {"neupan_controller", "NeupanController"},
        {"neupan", "NeupanController"},
    };
    return kAliases;
}

std::string ResolveControllerClass(const std::string& plugin_id) {
    const auto& aliases = ControllerClassAliases();
    const auto it = aliases.find(plugin_id);
    return it != aliases.end() ? it->second : plugin_id;
}

std::vector<PluginSpec> ParsePluginSpecs(
    const google::protobuf::RepeatedPtrField<std::string>& entries) {
    std::vector<PluginSpec> specs;
    specs.reserve(static_cast<size_t>(entries.size()));
    for (const auto& entry_str : entries) {
        if (entry_str.empty()) {
            continue;
        }
        PluginSpec spec;
        const size_t colon = entry_str.find(':');
        if (colon != std::string::npos) {
            spec.id = entry_str.substr(0, colon);
            spec.type = entry_str.substr(colon + 1);
        } else {
            spec.id = entry_str;
            spec.type = ResolveControllerClass(entry_str);
        }
        if (!spec.id.empty() && !spec.type.empty()) {
            specs.push_back(std::move(spec));
        }
    }
    return specs;
}

Time NowTime() {
    const auto now = std::chrono::system_clock::now().time_since_epoch();
    const auto sec = std::chrono::duration_cast<std::chrono::seconds>(now);
    const auto nsec =
        std::chrono::duration_cast<std::chrono::nanoseconds>(now - sec);
    Time stamp;
    stamp.set_sec(static_cast<int32_t>(sec.count()));
    stamp.set_nanosec(static_cast<uint32_t>(nsec.count()));
    return stamp;
}

double TimeDiffSeconds(const Time& a, const Time& b) {
    return static_cast<double>(a.sec() - b.sec()) +
           static_cast<double>(a.nanosec() - b.nanosec()) * 1e-9;
}

}  // namespace

ControllerServer::ControllerServer(const proto::ControllerOptions& options)
    : options_{options} {
    if (options_.has_costmap_2d_options() &&
        options_.costmap_2d_options().enabled()) {
        costmap_wrapper_ = std::make_shared<map::costmap_2d::Costmap2DWrapper>(
            options_.costmap_2d_options(), kLocalCostmapTopicName);
    }

    controller_frequency_ = options_.controller_frequency() > 0.0
                                ? options_.controller_frequency()
                                : 20.0;
    failure_tolerance_ = options_.failure_tolerance() > 0.0
                             ? options_.failure_tolerance()
                             : 0.0;
    publish_zero_velocity_ = options_.publish_zero_velocity();

    if (options_.has_checker_options() &&
        options_.checker_options().has_goal_checker()) {
        goal_reached_tolerance_ =
            options_.checker_options().goal_checker().xy_goal_tolerance() > 0.0
                ? options_.checker_options().goal_checker().xy_goal_tolerance()
                : 0.25;
    }

    costmap_update_timeout_ =
        automsgs::msgs::builtin_interfaces::DurationFromSeconds(300.0);

    tf_buffer_ = std::shared_ptr<transform::Buffer>(
        transform::Buffer::Instance(), [](transform::Buffer*) {});
    odom_smoother_ = std::make_shared<utils::OdomSmoother>();
}

ControllerServer::ControllerServer(const proto::ControllerOptions& options,
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap, NativeControllerIO io)
    : ControllerServer([&] {
        auto configured = options;
        configured.mutable_costmap_2d_options()->set_enabled(false);
        return configured;
    }()) {
    if (!costmap || !io.read_odometry || !io.publish_command || !std::isfinite(io.maximum_state_age) ||
        io.maximum_state_age <= 0 || io.maximum_state_age > 1)
        throw std::invalid_argument("native controller requires actual shared map, state and bounded command IO");
    options_ = options;
    native_io_ = std::move(io);
    costmap_wrapper_ = std::move(costmap);
    global_frame_ = costmap_wrapper_->getGlobalFrameID();
    robot_base_frame_ = costmap_wrapper_->getBaseFrameID();
}

ControllerServer::~ControllerServer() {
    Shutdown();
}

void ControllerServer::PublishLaserScanToControllers(
    const automsgs::msgs::sensor_msgs::LaserScan& laser_scan) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetLaserScan(laser_scan);
        }
        auto* neupan =
            dynamic_cast<controller::neupan_controller::NeupanController*>(
                entry.second.get());
        if (neupan != nullptr) {
            neupan->SetLaserScan(laser_scan);
        }
    }
}

void ControllerServer::PublishImageToControllers(
    const automsgs::msgs::sensor_msgs::Image& image) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetImage(image);
        }
    }
}

void ControllerServer::PublishPointCloudToControllers(
    const automsgs::msgs::sensor_msgs::PointCloud2& point_cloud) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetPointCloud(point_cloud);
        }
    }
}

void ControllerServer::PublishJointStateToControllers(
    const automsgs::msgs::sensor_msgs::JointState& joint_state) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetJointState(joint_state);
        }
    }
}

void ControllerServer::PublishImuToControllers(
    const automsgs::msgs::sensor_msgs::Imu& imu) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetImu(imu);
        }
    }
}

void ControllerServer::PublishCommandToControllers(
    const automsgs::msgs::geometry_msgs::TwistStamped& command) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetCommand(command);
        }
    }
}

void ControllerServer::PublishLidarBevToControllers(
    const automsgs::msgs::std_msgs::Float32MultiArray& array) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetLidarBevArray(array);
        }
    }
}

void ControllerServer::PublishRawTensorToControllers(
    const automsgs::msgs::std_msgs::Float32MultiArray& array) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy != nullptr) {
            policy->SetRawTensorArray(array);
        }
    }
}

void ControllerServer::PublishPolicyDiagnostics() {
    if (!policy_diagnostics_writer_) {
        return;
    }
    automsgs::msgs::diagnostic_msgs::DiagnosticArray array;
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy == nullptr) {
            continue;
        }
        auto* status = array.add_status();
        controller::policy_controller::FillDiagnosticStatus(
            policy->diagnostics(), entry.first, status);
    }
    if (array.status_size() > 0) {
        policy_diagnostics_writer_->Write(array);
    }
}

void ControllerServer::ReloadPolicyConfig(const std::string& config_path) {
    for (const auto& entry : controllers_) {
        auto* policy =
            dynamic_cast<controller::policy_controller::PolicyController*>(
                entry.second.get());
        if (policy == nullptr) {
            continue;
        }
        const bool ok = policy->LoadConfigAsync(
            config_path,
            [name = entry.first](bool success, const std::string& error) {
                if (success) {
                    AINFO << "PolicyController async reload ok: " << name;
                } else {
                    AWARN << "PolicyController async reload failed (" << name
                          << "): " << error;
                }
            });
        if (!ok) {
            AWARN << "PolicyController reload already in flight: "
                  << entry.first;
        }
    }
}

void ControllerServer::LoadPlugins() {
    if (plugins_loaded_) {
        return;
    }

    controllers_.clear();
    controller_ids_.clear();
    controller_ids_concat_.clear();
    goal_checkers_.clear();
    default_goal_checker_ids_.clear();
    progress_checkers_.clear();
    default_progress_checker_ids_.clear();

    std::vector<PluginSpec> specs;
    if (options_.controller_plugins_size() > 0) {
        specs = ParsePluginSpecs(options_.controller_plugins());
    } else {
        specs = {{"mppi_controller", "MppiController"}};
    }

    if (!follow_grid_buffer_) {
        follow_grid_buffer_ = std::make_shared<
            controller::mppi_controller::tools::GridMapBuffer>();
    }

    for (const auto& spec : specs) {
        if (controllers_.count(spec.id) > 0) {
            AWARN << "Duplicate controller plugin id ignored: " << spec.id;
            continue;
        }

        const std::string resolved = ResolveControllerClass(spec.type);
        common::ControllerInterface::SharedPtr instance;

        if (resolved == "MppiController" || resolved == "MPPIController") {
            auto ctrl =
                std::make_shared<controller::mppi_controller::MPPIController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            if (follow_grid_buffer_) {
                ctrl->SetGridMapBuffer(follow_grid_buffer_);
            }
            ctrl->Activate();
            instance = std::move(ctrl);
        } else if (resolved == "GracefulController") {
            auto ctrl = std::make_shared<controller::GracefulController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            ctrl->Activate();
            instance = std::move(ctrl);
        } else if (resolved == "RegulatedPurePursuitController") {
            auto ctrl = std::make_shared<
                controller::pure_pursuit_controller::RegulatedPurePursuitController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            ctrl->Activate();
            instance = std::move(ctrl);
        } else if (resolved == "NMPCController" || resolved == "NmpcController") {
            auto ctrl =
                std::make_shared<controller::nmpc_controller::NMPCController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            ctrl->Activate();
            instance = std::move(ctrl);
        } else if (resolved == "SandoController") {
            auto ctrl =
                std::make_shared<controller::sando_controller::SandoController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            ctrl->Activate();
            instance = std::move(ctrl);
        } else if (resolved == "PolicyController") {
            auto ctrl = std::make_shared<
                controller::policy_controller::PolicyController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            ctrl->Activate();
            instance = std::move(ctrl);
        } else if (resolved == "NeupanController" ||
                   resolved == "NeuPANController") {
            auto ctrl = std::make_shared<
                controller::neupan_controller::NeupanController>();
            ctrl->Configure(options_, spec.id, tf_buffer_, costmap_wrapper_);
            ctrl->Activate();
            instance = std::move(ctrl);
        } else {
            AWARN << "Unknown controller plugin type: " << resolved
                  << " for id: " << spec.id;
            continue;
        }

        controllers_.insert({spec.id, instance});
        controller_ids_.push_back(spec.id);
        if (!controller_ids_concat_.empty()) {
            controller_ids_concat_ += ", ";
        }
        controller_ids_concat_ += spec.id;
        AINFO << "Created controller plugin: " << spec.id
              << " (type = " << resolved << ")";
    }

    if (controllers_.empty()) {
        AFATAL << "No controller plugins loaded";
        return;
    }

    default_ids_ = controller_ids_;

    const auto& checker_opts = options_.checker_options();
    auto goal_checker = std::make_shared<checker::SimpleGoalChecker>();
    goal_checker->Initialize("goal_checker", costmap_wrapper_);
    if (checker_opts.has_goal_checker()) {
        const auto& gc = checker_opts.goal_checker();
        goal_checker->SetTolerances(
            gc.xy_goal_tolerance() > 0.0 ? gc.xy_goal_tolerance() : 0.10,
            gc.yaw_goal_tolerance() > 0.0 ? gc.yaw_goal_tolerance() : 0.20,
            gc.stateful(),
            gc.path_length_tolerance() > 0.0 ? gc.path_length_tolerance()
                                             : 0.35);
    } else {
        goal_checker->SetTolerances(goal_reached_tolerance_, 0.20, true, 0.35);
    }
    goal_checkers_.insert({"goal_checker", goal_checker});
    default_goal_checker_ids_.push_back("goal_checker");

    auto progress_checker = std::make_shared<checker::SimpleProgressChecker>();
    progress_checker->Initialize("progress_checker");
    if (checker_opts.has_progress_checker()) {
        const auto& pc = checker_opts.progress_checker();
        progress_checker->SetRequiredMovementRadius(
            pc.required_movement_radius() > 0.0
                ? pc.required_movement_radius()
                : 0.5);
        progress_checker->SetMovementTimeAllowance(
            pc.movement_time_allowance() > 0.0 ? pc.movement_time_allowance()
                                               : 10.0);
    } else {
        progress_checker->SetMovementTimeAllowance(10.0);
    }
    progress_checkers_.insert({"progress_checker", progress_checker});
    default_progress_checker_ids_.push_back("progress_checker");

    if (costmap_wrapper_) {
        global_frame_ = costmap_wrapper_->getGlobalFrameID();
        robot_base_frame_ = costmap_wrapper_->getBaseFrameID();
    }

    plugins_loaded_ = true;
    AINFO << "ControllerServer plugins loaded: controllers=["
          << controller_ids_concat_ << "]";
}

void ControllerServer::SetBehaviorLimit(BehaviorLimit limit) {
    behavior_limit_ = std::move(limit);
}

void ControllerServer::SetBehaviorPath(BehaviorPath provider) {
    behavior_path_ = std::move(provider);
}

void ControllerServer::Start() {
    if (costmap_wrapper_) {
        costmap_wrapper_->Start();
    }

    if (!node_) {
        node_ = autolink::CreateNode(kControllerServerNodeName);
    }
    if (node_) {
        AttachAutolinkNode(node_);
    }

    LoadPlugins();
}

void ControllerServer::Shutdown() {
    DetachAutolinkNode();
    cmd_vel_writer_.reset();
    plan_clear_writer_.reset();
    odom_reader_.reset();
    scan_reader_.reset();
    image_reader_.reset();
    point_cloud_reader_.reset();
    joint_state_reader_.reset();
    imu_reader_.reset();
    joint_command_writer_.reset();
    lidar_bev_reader_.reset();
    raw_tensor_reader_.reset();
    policy_reload_reader_.reset();
    policy_diagnostics_writer_.reset();
    map_reader_.reset();
    follow_grid_reader_.reset();
    if (costmap_wrapper_) {
        costmap_wrapper_->SetMapPublishCallback(nullptr);
    }
    costmap_writer_.reset();
    node_.reset();
    if (costmap_wrapper_) {
        costmap_wrapper_->Stop();
    }
    OnGoalExit();
}

void ControllerServer::SetSharedCostmap(
    std::shared_ptr<map::costmap_2d::Costmap2DWrapper> costmap) {
    if (!costmap) {
        return;
    }
    costmap_wrapper_ = std::move(costmap);
    global_frame_ = costmap_wrapper_->getGlobalFrameID();
    robot_base_frame_ = costmap_wrapper_->getBaseFrameID();
    plugins_loaded_ = false;
    LoadPlugins();
}

void ControllerServer::UpdateOdometry(
    const automsgs::msgs::nav_msgs::Odometry& odom) {
    if (odom_smoother_) {
        odom_smoother_->UpdateOdometry(odom);
    }
}

bool ControllerServer::GetLatestOdometry(
    automsgs::msgs::nav_msgs::Odometry& odom) const {
    if (native_io_) return ReadNativeOdometry(odom);
    return odom_smoother_ && odom_smoother_->GetLatestOdometry(odom);
}

bool ControllerServer::ReadNativeOdometry(automsgs::msgs::nav_msgs::Odometry& output) const {
    if (!native_io_) return false;
    try {
        const auto state = native_io_->read_odometry();
        if (!state || !state->has_header() || !state->header().has_stamp() || state->header().stamp().nanosec() >= 1000000000U ||
            state->header().frame_id() != global_frame_ || state->child_frame_id() != robot_base_frame_ ||
            !state->has_pose() || !state->pose().has_pose() || !state->pose().pose().has_pose() ||
            !state->has_twist() || !state->twist().has_twist()) return false;
        const auto& pose = state->pose().pose().pose(); const auto& q = pose.orientation();
        if (!state->pose().pose().has_header() || state->pose().pose().header().frame_id() != global_frame_ ||
            !state->pose().pose().header().has_stamp() ||
            state->pose().pose().header().stamp().sec() != state->header().stamp().sec() ||
            state->pose().pose().header().stamp().nanosec() != state->header().stamp().nanosec()) return false;
        if (!pose.has_position() || !pose.has_orientation()) return false;
        for (double value : {pose.position().x(),pose.position().y(),pose.position().z(),q.x(),q.y(),q.z(),q.w(),
            state->twist().twist().linear().x(),state->twist().twist().linear().y(),state->twist().twist().linear().z(),
            state->twist().twist().angular().x(),state->twist().twist().angular().y(),state->twist().twist().angular().z()})
            if (!std::isfinite(value)) return false;
        if (std::abs(q.x()*q.x()+q.y()*q.y()+q.z()*q.z()+q.w()*q.w()-1)>1e-3) return false;
        const double stamp = state->header().stamp().sec()+state->header().stamp().nanosec()*1e-9;
        const auto now = NowTime(); const double current = now.sec()+now.nanosec()*1e-9;
        if (stamp <= 0 || current < stamp || current-stamp > native_io_->maximum_state_age) return false;
        output = *state; return true;
    } catch (...) { return false; }
}

bool ControllerServer::FindControllerId(const std::string& c_name,
                                        std::string& current_controller) {
    auto resolve_alias = [&](const std::string& name) -> std::string {
        if (name == "FollowPath" || name == "follow_path" || name.empty()) {
            if (controllers_.count("mppi_controller") > 0) {
                return "mppi_controller";
            }
            if (controllers_.count("graceful_controller") > 0) {
                return "graceful_controller";
            }
            return controller_ids_.empty() ? std::string()
                                           : controller_ids_.front();
        }
        return name;
    };

    const std::string requested = resolve_alias(c_name);
    if (!requested.empty()) {
        if (controllers_.count(requested) == 0) {
            AWARN << "Controller id '" << requested << "' not found";
            return false;
        }
        current_controller = requested;
        return true;
    }
    if (!default_ids_.empty()) {
        current_controller = default_ids_.front();
        return true;
    }
    return false;
}

bool ControllerServer::FindGoalCheckerId(
    const std::string& c_name, std::string& current_goal_checker) {
    auto resolve_alias = [&](const std::string& name) -> std::string {
        if (name.empty() || name == "goal_checker") {
            return default_goal_checker_ids_.empty()
                       ? std::string()
                       : default_goal_checker_ids_.front();
        }
        return name;
    };

    const std::string requested = resolve_alias(c_name);
    if (!requested.empty()) {
        if (goal_checkers_.count(requested) == 0) {
            AWARN << "Goal checker id '" << requested << "' not found";
            return false;
        }
        current_goal_checker = requested;
        return true;
    }
    return false;
}

bool ControllerServer::FindProgressCheckerId(
    const std::string& c_name, std::string& current_progress_checker) {
    auto resolve_alias = [&](const std::string& name) -> std::string {
        if (name.empty() || name == "progress_checker") {
            return default_progress_checker_ids_.empty()
                       ? std::string()
                       : default_progress_checker_ids_.front();
        }
        return name;
    };

    const std::string requested = resolve_alias(c_name);
    if (!requested.empty()) {
        if (progress_checkers_.count(requested) == 0) {
            AWARN << "Progress checker id '" << requested << "' not found";
            return false;
        }
        current_progress_checker = requested;
        return true;
    }
    return false;
}

common::ControllerInterface* ControllerServer::GetActiveController() {
    if (current_controller_.empty() ||
        controllers_.count(current_controller_) == 0) {
        return nullptr;
    }
    return controllers_[current_controller_].get();
}

common::GoalChecker* ControllerServer::GetActiveGoalChecker() {
    if (current_goal_checker_.empty() ||
        goal_checkers_.count(current_goal_checker_) == 0) {
        return nullptr;
    }
    return goal_checkers_[current_goal_checker_].get();
}

common::ProgressChecker* ControllerServer::GetActiveProgressChecker() {
    if (current_progress_checker_.empty() ||
        progress_checkers_.count(current_progress_checker_) == 0) {
        return nullptr;
    }
    return progress_checkers_[current_progress_checker_].get();
}

void ControllerServer::PublishVelocity(
    const automsgs::msgs::geometry_msgs::TwistStamped& cmd_vel) {
    if (native_io_) {
        bool accepted = false;
        try { accepted = native_io_->publish_command(cmd_vel); } catch (...) {}
        if (!accepted) {
            last_cmd_vel_.Clear();
            *last_cmd_vel_.mutable_header()->mutable_stamp() = NowTime();
            last_cmd_vel_.mutable_header()->set_frame_id(robot_base_frame_);
            last_cmd_vel_.mutable_twist();  // Native transport requires an explicit actual zero-command payload.
            if (cmd_vel.twist().linear().x() || cmd_vel.twist().linear().y() || cmd_vel.twist().linear().z() ||
                cmd_vel.twist().angular().x() || cmd_vel.twist().angular().y() || cmd_vel.twist().angular().z()) {
                try { (void)native_io_->publish_command(last_cmd_vel_); } catch (...) {}
                throw common::ControllerException("native command admission or transport rejected the proposal");
            }
            AWARN << "native stop-command transport has not accepted zero velocity";
            return;
        }
        last_cmd_vel_ = cmd_vel; return;
    }
    last_cmd_vel_ = cmd_vel;
    if (cmd_vel_writer_) {
        cmd_vel_writer_->Write(cmd_vel);
    }
    if (joint_command_writer_) {
        if (auto* policy =
                dynamic_cast<controller::policy_controller::PolicyController*>(
                    GetActiveController())) {
            if (policy->HasJointCommand()) {
                joint_command_writer_->Write(policy->LastJointCommand());
            }
        }
    }
}

void ControllerServer::PublishZeroVelocity() {
    automsgs::msgs::geometry_msgs::TwistStamped zero;
    zero.mutable_twist();
    *zero.mutable_header()->mutable_stamp() = NowTime();
    zero.mutable_header()->set_frame_id( robot_base_frame_);
    PublishVelocity(zero);
}

void ControllerServer::ComputeControl(bool reset_plugins) {
    if (!plugins_loaded_) {
        LoadPlugins();
    }

    if (current_path_.poses().empty()) {
        throw common::InvalidPath("FollowPath received an empty path");
    }

    if (!FindControllerId(follow_controller_id_, current_controller_)) {
        throw common::InvalidController("No valid controller for FollowPath");
    }
    if (!FindGoalCheckerId(follow_goal_checker_id_, current_goal_checker_)) {
        throw common::InvalidController("No valid goal checker for FollowPath");
    }
    if (!FindProgressCheckerId(follow_progress_checker_id_,
                               current_progress_checker_)) {
        throw common::InvalidController(
            "No valid progress checker for FollowPath");
    }

    auto* controller = GetActiveController();
    auto* goal_checker = GetActiveGoalChecker();
    auto* progress_checker = GetActiveProgressChecker();
    if (!controller || !goal_checker || !progress_checker) {
        throw common::InvalidController("ControllerServer plugins not ready");
    }

    if (reset_plugins) {
        goal_checker->Reset();
        progress_checker->Reset();
        controller->Reset();
    }
    controller->SetPlan(current_path_);
    if (plan_clear_writer_ && !current_path_.poses().empty()) {
        plan_clear_writer_->Write(current_path_);
    }

    if (!current_path_.poses().empty()) {
        end_pose_ = current_path_.poses(current_path_.poses_size() - 1);
    }

    last_valid_cmd_time_ = NowTime();
    follow_path_active_ = true;
    controllers_active_ = true;

    AINFO << "nav follow start controller=" << current_controller_
          << " poses=" << current_path_.poses_size()
          << (reset_plugins ? "" : " reuse");

    automsgs::msgs::geometry_msgs::PoseStamped pose;
    if (reset_plugins && GetRobotPose(pose) && costmap_wrapper_ &&
        costmap_wrapper_->getCostmap()) {
        unsigned int mx = 0;
        unsigned int my = 0;
        auto* grid = costmap_wrapper_->getCostmap();
        if (grid->worldToMap(pose.pose().position().x(),
                             pose.pose().position().y(), mx, my) &&
            grid->getCost(mx, my) >=
                map::costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
            AWARN << "nav recover trigger reason=in_obstacle xy="
                  << ::autonomy::common::NavXY{pose.pose().position().x(),
                                               pose.pose().position().y()}
                  << " stage=follow_start";
            throw common::PatienceExceeded(
                "robot in obstacle; triggering backup recovery");
        }
    }
}

bool FollowPathLimits::Valid() const {
    const auto valid = [](const std::optional<double>& value) {
        return !value || (std::isfinite(*value) && *value > 0.0);
    };
    return valid(linear_speed) && valid(angular_speed) && valid(lateral_accel) &&
           valid(linear_accel) && valid(angular_accel);
}

void FollowPathLimits::Apply(
    automsgs::msgs::geometry_msgs::TwistStamped& command,
    const automsgs::msgs::geometry_msgs::TwistStamped& previous,
    double period_seconds) const {
    if (!linear_speed && !angular_speed && !lateral_accel &&
        !linear_accel && !angular_accel) return;
    const auto& twist = command.twist();
    const double speed = std::hypot(twist.linear().x(), twist.linear().y());
    const double yaw = std::abs(twist.angular().z());
    if (!Valid() || !std::isfinite(speed) || !std::isfinite(yaw)) {
        throw common::ControllerException("Invalid bounded FollowPath command");
    }
    double scale = 1.0;
    if (linear_speed && speed > *linear_speed) scale = *linear_speed / speed;
    if (angular_speed && yaw > *angular_speed) {
        scale = std::min(scale, *angular_speed / yaw);
    }
    // Both factors scale together, so lateral acceleration scales quadratically.
    const double lateral = speed * yaw;
    if (lateral_accel && lateral > *lateral_accel) {
        scale = std::min(scale, std::sqrt(*lateral_accel / lateral));
    }
    if (linear_accel || angular_accel) {
        const auto& last = previous.twist();
        if (!std::isfinite(period_seconds) || period_seconds <= 0.0 ||
            !std::isfinite(last.linear().x()) || !std::isfinite(last.linear().y()) ||
            !std::isfinite(last.angular().z())) {
            throw common::ControllerException("Invalid FollowPath ramp input");
        }
        if (linear_accel && speed > 0.0) {
            // Only velocity along the requested direction carries over.
            const double projected = last.linear().x() * (twist.linear().x() / speed) +
                                     last.linear().y() * (twist.linear().y() / speed);
            const double cap = std::max(0.0, projected) + *linear_accel * period_seconds;
            scale = std::min(scale, cap / speed);
        }
        if (angular_accel && yaw > 0.0) {
            const double aligned = twist.angular().z() < 0.0
                ? -last.angular().z() : last.angular().z();
            const double cap = std::max(0.0, aligned) + *angular_accel * period_seconds;
            scale = std::min(scale, cap / yaw);
        }
    }
    if (scale >= 1.0) return;
    auto* linear = command.mutable_twist()->mutable_linear();
    linear->set_x(linear->x() * scale);
    linear->set_y(linear->y() * scale);
    command.mutable_twist()->mutable_angular()->set_z(twist.angular().z() * scale);
}

void ControllerServer::ComputeAndPublishVelocity(const FollowPathLimits& limits,
                                                  double period_seconds) {
    if (!follow_path_active_) {
        return;
    }

    auto* controller = GetActiveController();
    auto* goal_checker = GetActiveGoalChecker();
    auto* progress_checker = GetActiveProgressChecker();
    if (!controller || !goal_checker || !progress_checker) {
        throw common::InvalidController("Active controller/checker missing");
    }

    automsgs::msgs::geometry_msgs::PoseStamped pose;
    if (!GetRobotPose(pose)) {
        // A slow policy inference may briefly outlive one feedback sample.
        // Stop commanding during the gap, but keep the action alive long
        // enough for the next acquisition instead of turning a transient
        // delay into a navigation failure. Never replay the previous twist.
        if (publish_zero_velocity_) {
            PublishZeroVelocity();
        }
        const double gap = TimeDiffSeconds(NowTime(), last_valid_cmd_time_);
        const double tolerance = native_io_
            ? std::max(1.0, 2.0 * native_io_->maximum_state_age)
            : 0.0;
        if (gap <= tolerance) {
            AWARN_EVERY(20) << "nav follow waiting for fresh native pose gap="
                            << gap;
            return;
        }
        throw common::ControllerTFError("Failed to obtain robot pose");
    }

    if (pose.header().stamp().sec() == 0 && pose.header().stamp().nanosec() == 0) {
        *pose.mutable_header()->mutable_stamp() = NowTime();
    }

    automsgs::msgs::nav_msgs::Odometry odom;
    automsgs::msgs::geometry_msgs::TwistStamped velocity;
    velocity.mutable_header()->set_frame_id( robot_base_frame_);
    if (GetLatestOdometry(odom)) {
        *velocity.mutable_header()->mutable_stamp() = odom.header().stamp();
        *velocity.mutable_twist() = odom.twist().twist();
    } else {
        if (native_io_) throw common::ControllerTFError("native control has no actual acquisition velocity feedback");
        *velocity.mutable_header()->mutable_stamp() = pose.header().stamp();
        velocity.mutable_twist();
    }
    // Use acquisition timestamps before the plugin-specific warm-start restamp.
    // Run outside the costmap lock. Behavior can only restrict a plugin command.
    std::optional<double> behavior_cap;
    if (behavior_limit_) {
        try {
            behavior_cap = behavior_limit_(current_path_, pose, velocity);
        } catch (...) {
            PublishZeroVelocity();
            throw common::ControllerException("Behavior evaluation failed");
        }
        if (!behavior_cap || !std::isfinite(*behavior_cap) || *behavior_cap < 0.0) {
            PublishZeroVelocity();
            return;
        }
        if (behavior_path_) {
            automsgs::msgs::nav_msgs::Path local_ref;
            if (behavior_path_(local_ref) && local_ref.poses_size() > 0) {
                controller->SetPlan(local_ref);
            }
        }
    }
    if (velocity.header().stamp().sec() == 0 &&
        velocity.header().stamp().nanosec() == 0) {
        *velocity.mutable_header()->mutable_stamp() = pose.header().stamp();
    }
    /*
     * The policy controller warm-starts from the measured twist. When the
     * odometry path stalls while the pose keeps updating, the retained twist
     * is still the last known base state, so restamp it with the pose time
     * instead of rejecting every cycle as stale feedback.
     */
    {
        const double pose_seconds =
            pose.header().stamp().sec() + pose.header().stamp().nanosec() * 1e-9;
        const double velocity_seconds = velocity.header().stamp().sec() +
                                        velocity.header().stamp().nanosec() * 1e-9;
        if (pose_seconds > 0.0 && velocity_seconds > 0.0 &&
            pose_seconds - velocity_seconds > 0.2) {
            *velocity.mutable_header()->mutable_stamp() = pose.header().stamp();
        }
    }

    if (!progress_checker->Check(pose)) {
        throw common::FailedToMakeProgress(
            "Failed to make progress towards goal");
    }

    automsgs::msgs::geometry_msgs::TwistStamped cmd_vel;
    std::string message;
    uint32_t code = proto::CONTROLLER_RESULT_SUCCESS;

    // PolicyController locks costmap internally for crop/collision and may
    // spend tens of ms in inference — avoid holding the map mutex across Run.
    const bool is_policy =
        dynamic_cast<controller::policy_controller::PolicyController*>(
            controller) != nullptr;
    std::unique_lock<map::costmap_2d::Costmap2D::mutex_t> costmap_lock;
    if (!is_policy && costmap_wrapper_ && costmap_wrapper_->getCostmap()) {
        costmap_lock = std::unique_lock<map::costmap_2d::Costmap2D::mutex_t>(
            *(costmap_wrapper_->getCostmap()->getMutex()));
    }

    try {
        code = controller->ComputeVelocityCommands(
            pose, velocity, cmd_vel, goal_checker, message);
    } catch (const common::ControllerException& ex) {
        code = proto::CONTROLLER_RESULT_FAILURE;
        message = ex.what();
    }

    if (is_policy) {
        PublishPolicyDiagnostics();
    }

    if (code != proto::CONTROLLER_RESULT_SUCCESS) {
        // A failed computation grants no authority to replay a previous command.
        // In particular, replay must never override a plugin's collision stop.
        // failure_tolerance is a retry window while stationary.
        PublishZeroVelocity();
        const bool retryable = code == proto::CONTROLLER_RESULT_NO_VALID_CMD ||
                               code == proto::CONTROLLER_RESULT_FAILURE ||
                               code == proto::CONTROLLER_RESULT_COLLISION;
        if (!retryable) {
            throw common::ControllerException("Controller stopped (code=" +
                                              std::to_string(code) + "): " + message);
        }
        if (costmap_wrapper_ && costmap_wrapper_->getCostmap()) {
            unsigned int mx = 0;
            unsigned int my = 0;
            auto* grid = costmap_wrapper_->getCostmap();
            if (grid->worldToMap(pose.pose().position().x(),
                                 pose.pose().position().y(), mx, my) &&
                grid->getCost(mx, my) >=
                    map::costmap_2d::INSCRIBED_INFLATED_OBSTACLE) {
                AWARN << "nav recover trigger reason=in_obstacle xy="
                      << ::autonomy::common::NavXY{pose.pose().position().x(),
                                       pose.pose().position().y()};
                throw common::PatienceExceeded(
                    "robot in obstacle; triggering backup recovery");
            }
        }
        if (failure_tolerance_ > 0.0) {
            const double elapsed =
                TimeDiffSeconds(NowTime(), last_valid_cmd_time_);
            if (elapsed > failure_tolerance_) {
                if (publish_zero_velocity_) {
                    PublishZeroVelocity();
                }
                throw common::PatienceExceeded(
                    "Controller patience exceeded: " + message);
            }
            AWARN_EVERY(20) << "nav follow retry code=" << code
                            << " msg=" << message;
            return;
        }
        if (publish_zero_velocity_) {
            PublishZeroVelocity();
        }
        throw common::ControllerException("Controller failed: " + message);
    }

    last_valid_cmd_time_ = NowTime();
    if (cmd_vel.header().frame_id().empty()) {
        cmd_vel.mutable_header()->set_frame_id(robot_base_frame_);
    }
    if (cmd_vel.header().stamp().sec() == 0 &&
        cmd_vel.header().stamp().nanosec() == 0) {
        *cmd_vel.mutable_header()->mutable_stamp() = NowTime();
    }
    if (behavior_cap) {
        auto bounded = limits;
        if (*behavior_cap == 0.0) {
            // Preserve a pure in-place rotation, never turn a moving arc
            // into a new command about a different center.
            if (cmd_vel.twist().linear().x() != 0.0 || cmd_vel.twist().linear().y() != 0.0) {
                PublishZeroVelocity();
                return;
            }
        } else if (!bounded.linear_speed || *behavior_cap < *bounded.linear_speed) {
            bounded.linear_speed = *behavior_cap;
        }
        bounded.Apply(cmd_vel, last_cmd_vel_, period_seconds);
    } else {
        limits.Apply(cmd_vel, last_cmd_vel_, period_seconds);
    }
    PublishVelocity(cmd_vel);
}

void ControllerServer::UpdateGlobalPath() {
    if (!follow_path_active_ || current_path_.poses().empty()) {
        return;
    }
    auto* controller = GetActiveController();
    if (controller) {
        controller->SetPlan(current_path_);
    }
}

void ControllerServer::OnGoalExit(bool clear_visual_plan) {
    // Drop MPPI / controller overlays before clearing active plugin ids.
    if (auto* controller = GetActiveController()) {
        controller->Reset();
    }

    follow_path_active_ = false;
    controllers_active_ = false;
    follow_path_is_closed_ = false;
    follow_has_last_travel_pose_ = false;
    follow_path_length_ = 0.0;
    follow_distance_traveled_ = 0.0;
    follow_min_distance_before_goal_ = 0.0;
    follow_controller_id_.clear();
    follow_goal_checker_id_.clear();
    follow_progress_checker_id_.clear();
    current_controller_.clear();
    current_goal_checker_.clear();
    current_progress_checker_.clear();
    current_path_.mutable_poses()->Clear();

    // Clear latched /plan only when the follow is actually over. Preempt
    // (new path, same goal) must not publish empty — that flashes Autoviz.
    if (clear_visual_plan && plan_clear_writer_) {
        automsgs::msgs::nav_msgs::Path empty;
        empty.mutable_header()->set_frame_id(
            global_frame_.empty() ? "map" : global_frame_);
        *empty.mutable_header()->mutable_stamp() = NowTime();
        plan_clear_writer_->Write(empty);
    }

    if (publish_zero_velocity_) {
        PublishZeroVelocity();
    }
}

bool ControllerServer::IsGoalReached() {
    if (!follow_path_active_ || current_path_.poses().empty()) {
        return false;
    }

    auto* goal_checker = GetActiveGoalChecker();
    if (!goal_checker) {
        return false;
    }

    automsgs::msgs::geometry_msgs::PoseStamped pose;
    if (!GetRobotPose(pose)) {
        return false;
    }

    automsgs::msgs::nav_msgs::Odometry odom;
    automsgs::msgs::geometry_msgs::Twist velocity;
    if (GetLatestOdometry(odom)) {
        velocity = odom.twist().twist();
    }

    // Use the goal captured at FollowPath start so in-controller path pruning
    // cannot change the terminal pose used for success.
    const bool reached =
        goal_checker->IsGoalReached(pose.pose(), end_pose_.pose(), velocity);
    if (reached) {
        const double dist = std::hypot(
            pose.pose().position().x() - end_pose_.pose().position().x(),
            pose.pose().position().y() - end_pose_.pose().position().y());
        AINFO << "FollowPath goal reached: dist=" << dist << " m";
    }
    return reached;
}

bool ControllerServer::GetRobotPose(
    automsgs::msgs::geometry_msgs::PoseStamped& pose) {
    if (native_io_) {
        automsgs::msgs::nav_msgs::Odometry state;
        if (!ReadNativeOdometry(state)) return false;
        pose = state.pose().pose(); *pose.mutable_header() = state.header();
        return true;
    }
    if (costmap_wrapper_ && costmap_wrapper_->getRobotPose(pose)) {
        return true;
    }

    const std::string map_frame =
        global_frame_.empty() ? "map" : global_frame_;
    const std::string base_frame =
        robot_base_frame_.empty() ? "base_link" : robot_base_frame_;

    if (tf_buffer_) {
        try {
            const auto tf = tf_buffer_->lookupTransform(
                map_frame, base_frame,
                automsgs::msgs::builtin_interfaces::ZeroTime(), 0.05f);
            pose.mutable_header()->set_frame_id(map_frame);
            *pose.mutable_header()->mutable_stamp() = tf.header().stamp();
            pose.mutable_pose()->mutable_position()->set_x(
                tf.transform().translation().x());
            pose.mutable_pose()->mutable_position()->set_y(
                tf.transform().translation().y());
            pose.mutable_pose()->mutable_position()->set_z(
                tf.transform().translation().z());
            *pose.mutable_pose()->mutable_orientation() =
                tf.transform().rotation();
            return true;
        } catch (const std::exception& ex) {
            ADEBUG << "GetRobotPose TF fallback failed: " << ex.what();
        }
    }

    // Odometry is usually in the odom frame — never treat it as map pose for
    // goal checking / path following.
    return false;
}

}  // namespace control
}  // namespace autonomy
