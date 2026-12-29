# Copyright 2026 The OpenRobotic Beginner Authors (duyongquan)
# Licensed under the Apache License, Version 2.0.
autoloop_library(autoloop_robot_safety_guard
  SOURCES
    safety_guard.cpp
    hardware_watchdog.cpp
  DEPENDENCIES
    autoloop_common_base
)
autoloop_test(autoloop_robot_safety_guard_test
  SOURCES
    safety_guard_test.cpp
  DEPENDENCIES
    autoloop_robot_safety_guard
)
