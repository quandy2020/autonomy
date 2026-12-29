/*
 * Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
 * Licensed under the Apache License, Version 2.0.
 */

#include "robot/data_agent/snapshot_writer/mcap_exporter.hpp"
#include "robot/data_agent/snapshot_writer/snapshot_writer.hpp"

#include <filesystem>

#include <gtest/gtest.h>

TEST(McapExporter, EmptyOk) {
    EXPECT_TRUE(autoloop::robot::ExportMcap("/tmp/autoloop_empty.mcap", {}));
}

TEST(SnapshotWriter, RoutesUnadmittedToDiagnostics) {
    const auto root =
        std::filesystem::temp_directory_path() / "autoloop_snap_test";
    std::filesystem::remove_all(root);

    autoloop::robot::SnapshotWriter w({root.string(), "robot_x"});
    autoloop::robot::TriggerEvent ev;
    ev.kind = autoloop::robot::TriggerKind::kManual;
    ev.priority = autoloop::robot::Priority::kP2;

    autoloop::robot::VersionCheck unadm;
    unadm.admitted = false;
    unadm.missing = {"policy_version"};

    std::string ep_dir;
    ASSERT_TRUE(w.Write({}, ev, unadm, &ep_dir).ok());
    EXPECT_NE(ep_dir.find("diagnostics"), std::string::npos);
    EXPECT_TRUE(std::filesystem::exists(ep_dir + "/snapshot.mcap"));
    EXPECT_TRUE(std::filesystem::exists(ep_dir + "/sidecar.pb"));
}
