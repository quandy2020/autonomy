/*
 * Copyright 2026 The Openbot Authors
 */

#include "robot/recorder/safety_latch.hpp"

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace autoloop {
namespace robot {
namespace recorder {
namespace {

namespace fs = std::filesystem;

std::string RuntimeRoot() {
    if (const char* xdg = std::getenv("XDG_RUNTIME_DIR");
        xdg != nullptr && xdg[0] != '\0') {
        return std::string(xdg) + "/autonomy";
    }
    if (const char* home = std::getenv("HOME");
        home != nullptr && home[0] != '\0') {
        return std::string(home) + "/.autonomy/runtime";
    }
    return "/tmp/autonomy";
}

}  // namespace

std::string SafetyLatch::DefaultPath() {
    if (const char* override_path = std::getenv("AUTOLOOP_SAFETY_LATCH_PATH");
        override_path != nullptr && override_path[0] != '\0') {
        return override_path;
    }
    if (const char* override_path = std::getenv("AUTONOMY_SAFETY_LATCH_PATH");
        override_path != nullptr && override_path[0] != '\0') {
        return override_path;
    }
    return RuntimeRoot() + "/safety_latch";
}

SafetyLatch::SafetyLatch(std::string path) : path_(std::move(path)) {}

bool SafetyLatch::IsLatched() const {
    std::error_code ec;
    const bool exists = fs::exists(path_, ec);
    if (ec) {
        return true;  // Fail-closed if filesystem stat fails.
    }
    if (!exists) {
        return false;
    }
    std::ifstream in(path_);
    if (!in) {
        return true;  // File exists but unreadable -> fail-closed.
    }
    std::string line;
    if (!std::getline(in, line) || line.empty()) {
        return true;  // Truncated/corrupted latch file -> fail-closed.
    }
    if (line[0] == '0') {
        return false;
    }
    return true;  // '1' or any unexpected byte -> fail-closed.
}

std::string SafetyLatch::Reason() const {
    std::ifstream in(path_);
    if (!in) {
        return {};
    }
    std::string line;
    std::getline(in, line);  // latched flag
    std::string reason;
    std::getline(in, reason);
    return reason;
}

bool SafetyLatch::SetLatched(bool latched, const std::string& reason) {
    try {
        const auto parent = fs::path(path_).parent_path();
        if (!parent.empty()) {
            fs::create_directories(parent);
        }
    } catch (...) {
        return false;
    }
    const std::string tmp = path_ + ".tmp";
    {
        std::ofstream out(tmp, std::ios::trunc);
        if (!out) {
            return false;
        }
        out << (latched ? '1' : '0') << '\n' << reason << '\n';
        out.flush();
        if (!out) {
            return false;
        }
    }
    std::error_code ec;
    fs::rename(tmp, path_, ec);
    if (ec) {
        fs::remove(tmp, ec);
        return false;
    }
    return true;
}

}  // namespace recorder
}  // namespace robot
}  // namespace autoloop
