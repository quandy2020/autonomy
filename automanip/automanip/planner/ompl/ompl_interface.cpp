/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/planner/ompl/ompl_interface.hpp"

#include "autolink/plugin_manager/plugin_manager.hpp"
#include "autonomy/common/logging.hpp"

namespace automanip {
namespace planner {

bool OmplInterface::Init(const std::string& default_planner_id,
                         const std::string& config_path) {
  planner_ = CreateOmplPlanner();
  if (!planner_ || !planner_->Init("ompl")) {
    return false;
  }
  default_id_ = default_planner_id;
  context_.SetPlanner(planner_);
  context_.SetConstraintSamplerManager(&sampler_manager_);
  sampler_manager_.LoadExternalPluginDescriptions("");

  const auto path = config_path.empty() ? OmplConfigPath() : config_path;
  std::string err;
  if (path.empty()) {
    SetPlannerConfigs(DefaultOmplPlannerConfigs());
  } else if (!LoadPlannerConfigs(path, &err)) {
    AERROR << "OmplInterface config load failed: " << err;
    return false;
  }
  return default_id_.empty() || LookupConfig(default_id_) ||
         !CanonicalOmplPlanner(default_id_).empty();
}

bool OmplInterface::LoadPlannerConfigs(const std::string& path,
                                       std::string* error) {
  std::vector<OmplPlannerConfig> cfgs;
  if (!LoadOmplPlannerConfigsFile(path, &cfgs, error)) {
    return false;
  }
  SetPlannerConfigs(std::move(cfgs));
  return true;
}

const OmplPlannerConfig* OmplInterface::LookupConfig(
    const std::string& planner_id) const {
  if (planner_id.empty()) {
    return nullptr;
  }
  const auto it = by_name_.find(planner_id);
  if (it != by_name_.end()) {
    return &it->second;
  }
  return nullptr;
}

::automanip::proto::MotionPlanResponse OmplInterface::Plan(const MotionPlanRequest& request) {
  const auto& id =
      request.pb.planner_id().empty() ? default_id_ : request.pb.planner_id();
  OmplPlannerConfig cfg;
  cfg.planner_id = id;
  const auto* found = LookupConfig(id);
  if (!found) {
    const auto group = request.pb.group().empty() ? "arm" : request.pb.group();
    found = LookupConfig(group + "[" + id + "]");
  }
  if (found) cfg = *found;
  auto context = context_;
  context.SetConfig(cfg);
  return context.Solve(request);
}

bool OmplInterfacePlanner::Init(const std::string& planner_id) {
  planner_id_ = planner_id.empty() ? "ompl" : planner_id;
  return interface_.Init(planner_id_);
}

::automanip::proto::MotionPlanResponse OmplInterfacePlanner::Plan(
    const MotionPlanRequest& request) {
  MotionPlanRequest req = request;
  if (req.pb.planner_id().empty()) {
    req.pb.set_planner_id(planner_id_);
  }
  return interface_.Plan(req);
}

common::PlannerInterface::SharedPtr CreateOmplInterfacePlanner() {
  return std::make_shared<OmplInterfacePlanner>();
}

AUTOLINK_PLUGIN_MANAGER_REGISTER_PLUGIN(OmplInterfacePlanner, common::PlannerInterface);

}  // namespace planner
}  // namespace automanip
