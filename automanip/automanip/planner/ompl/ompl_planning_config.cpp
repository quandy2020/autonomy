/*
 * Copyright 2026 The Openbot Authors
 */

#include "automanip/planner/ompl/ompl_planning_config.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_map>
#include <unordered_set>
#include <utility>

#include "autonomy/common/conf_loader.hpp"

namespace automanip {
namespace planner {

std::string OmplConfigPath() {
  std::string path;
  if (::autonomy::common::ResolveModuleConfPath("manipulation",
                                                "ompl_planning.conf", &path))
    return path;
  const auto installed =
      std::filesystem::path(::autonomy::common::AutonomyWorkRoot()) /
      "share/automanip/conf/ompl_planning.conf";
  return std::filesystem::is_regular_file(installed) ? installed.string() : "";
}

std::string CanonicalOmplPlanner(const std::string& id) {
  static const std::unordered_map<std::string, std::string> types = {
      {"ompl", "RRTConnect"},
      {"ompl_interface", "RRTConnect"},
      {"omplplanner", "RRTConnect"},
      {"omplinterfaceplanner", "RRTConnect"},
      {"rrtconnect", "RRTConnect"},
      {"rrt_connect", "RRTConnect"},
      {"rrt", "RRT"},
      {"rrtstar", "RRTstar"},
      {"rrt*", "RRTstar"},
      {"prm", "PRM"},
      {"prmstar", "PRMstar"},
      {"lazyprm", "LazyPRM"},
      {"lazyprmstar", "LazyPRMstar"},
      {"kpiece", "KPIECE"},
      {"kpiece1", "KPIECE"},
      {"bitrrt", "BiTRRT"},
      {"est", "EST"}};
  std::string key = id;
  for (char& c : key)
    if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
  const auto it = types.find(key);
  return it == types.end() ? std::string{} : it->second;
}

bool ValidOmplConfig(const OmplPlannerConfig& c) {
  const auto type = CanonicalOmplPlanner(c.planner_id);
  const bool optimizes = type == "RRTstar" || type == "PRM" ||
                         type == "PRMstar" || type == "LazyPRM" ||
                         type == "LazyPRMstar";
  if (!c.roadmap_path.empty() &&
      ((type != "LazyPRM" && type != "LazyPRMstar") || c.max_attempts != 1 ||
       !std::filesystem::path(c.roadmap_path).is_absolute()))
    return false;
  return !type.empty() && std::isfinite(c.planning_time) &&
         c.planning_time > 0 && c.max_attempts > 0 &&
         std::isfinite(c.goal_joint_tolerance) && c.goal_joint_tolerance > 0 &&
         c.longest_valid_segment_fraction > 0 &&
         c.longest_valid_segment_fraction <= 1 &&
         std::isfinite(c.clearance_weight) && c.clearance_weight >= 0 &&
         (c.clearance_weight == 0 || optimizes) &&
         std::isfinite(c.clearance_distance) && c.clearance_distance > 0;
}

double ClearancePenalty(double distance, double threshold) {
  if (!std::isfinite(distance) || !std::isfinite(threshold) || threshold <= 0)
    return std::numeric_limits<double>::infinity();
  const double gap = 1 - std::clamp(distance / threshold, 0.0, 1.0);
  return gap * gap;
}

std::vector<OmplPlannerConfig> DefaultOmplPlannerConfigs() {
  return {
      {"arm[RRTConnect]", "RRTConnect", 1.0, 3, 1e-3, 0.01},
      {"arm[RRT]", "RRT", 1.0, 3, 1e-3, 0.01},
      {"arm[RRTstar]", "RRTstar", 2.0, 2, 1e-3, 0.01},
      {"arm[KPIECE]", "KPIECE", 1.5, 3, 1e-3, 0.01},
      {"arm[PRM]", "PRM", 2.0, 2, 1e-3, 0.01},
      {"arm[PRMstar]", "PRMstar", 2.0, 2, 1e-3, 0.01},
      {"arm[LazyPRM]", "LazyPRM", 2.0, 2, 1e-3, 0.01},
      {"arm[LazyPRMstar]", "LazyPRMstar", 2.0, 2, 1e-3, 0.01},
      {"arm[RRTstarClearance]", "RRTstar", 2.0, 1, 1e-3, 0.01, 4.0, 0.1},
      {"arm[BiTRRT]", "BiTRRT", 1.5, 3, 1e-3, 0.01},
      {"arm[EST]", "EST", 1.5, 3, 1e-3, 0.01},
  };
}

bool LoadOmplPlannerConfigsFile(const std::string& path,
                                std::vector<OmplPlannerConfig>* configs,
                                std::string* error) {
  if (!configs) {
    return false;
  }
  if (error) error->clear();
  std::ifstream in(path);
  if (!in) {
    if (error) {
      *error = "cannot open " + path;
    }
    return false;
  }
  std::vector<OmplPlannerConfig> parsed;
  std::unordered_set<std::string> names;
  std::string line;
  int number = 0;
  while (std::getline(in, line)) {
    ++number;
    std::istringstream iss(line.substr(0, line.find('#')));
    OmplPlannerConfig c;
    if (!(iss >> c.name)) continue;
    const auto optional = [&](auto& value) {
      if (!iss.eof()) iss >> std::ws;
      return iss.eof() || static_cast<bool>(iss >> value);
    };
    if (!(iss >> c.planner_id >> c.planning_time >> c.max_attempts) ||
        !optional(c.goal_joint_tolerance) ||
        !optional(c.longest_valid_segment_fraction) ||
        !optional(c.clearance_weight) || !optional(c.clearance_distance) ||
        !optional(c.roadmap_path) || (!iss.eof() && !(iss >> std::ws).eof()) ||
        !ValidOmplConfig(c) || !names.insert(c.name).second) {
      if (error)
        *error = path + ":" + std::to_string(number) +
                 " invalid or duplicate OMPL config " + c.name;
      return false;
    }
    parsed.push_back(std::move(c));
  }
  if (in.bad() || parsed.empty()) {
    if (error) *error = "Empty or unreadable OMPL config " + path;
    return false;
  }
  *configs = std::move(parsed);
  return true;
}

}  // namespace planner
}  // namespace automanip
