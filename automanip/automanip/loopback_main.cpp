/*
 * Copyright 2026 The Openbot Authors
 *
 * Standalone fake hardware for the trajectory / joint_states contract.
 */

#include <cstdlib>
#include <string>
#include <vector>

#include <CLI/CLI.hpp>
#include <glog/logging.h>

#include "autolink/autolink.hpp"
#include "autonomy/common/cli_options.hpp"
#include "autonomy/common/logging.hpp"
#include "automanip/constants.hpp"
#include "automanip/motion/execution/loopback_joint_driver.hpp"

int main(int argc, char** argv) {
  CLI::App app{"automanip.loopback"};
  autonomy::common::BindCommonOptions(app);
  std::string traj = automanip::kJointTrajectoryTopic;
  std::string joints = automanip::kJointStatesTopic;
  std::vector<std::string> names{"joint1", "joint2"};
  app.add_option("--trajectory", traj)->capture_default_str();
  app.add_option("--joint-states", joints)->capture_default_str();
  app.add_option("--joints", names, "Joint names in order");
  autonomy::common::ParseOrExit(app, argc, argv);
  FLAGS_alsologtostderr = true;
  autolink::Init(argv[0]);

  auto node = autolink::CreateNode("automanip_loopback");
  automanip::execution::LoopbackJointDriver driver;
  driver.SetJointNames(names);
  if (!driver.Init(node, traj, joints)) {
    AERROR << "loopback init failed";
    return EXIT_FAILURE;
  }
  driver.Start();
  AINFO << "loopback running traj=" << traj << " js=" << joints;
  autolink::WaitForShutdown();
  driver.Stop();
  return EXIT_SUCCESS;
}
