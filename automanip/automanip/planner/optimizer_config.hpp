// Copyright 2026 The Openbot Authors
#pragma once

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "autonomy/common/conf_loader.hpp"

namespace automanip::planner::optimizer_config {

inline std::string Trim(const std::string& text) {
  const auto begin = text.find_first_not_of(" \t\r");
  if (begin == std::string::npos) return {};
  return text.substr(begin, text.find_last_not_of(" \t\r") - begin + 1);
}

template <typename T>
bool Parse(const std::string& value, T* result) {
  std::istringstream input(value);
  return (input >> *result) && input.eof() && std::isfinite(*result);
}

inline bool Parse(const std::string& value, bool* result) {
  if (value == "true" || value == "True" || value == "1")
    *result = true;
  else if (value == "false" || value == "False" || value == "0")
    *result = false;
  else
    return false;
  return true;
}

inline bool Parse(const std::string& value, std::vector<double>* result) {
  std::istringstream input(value);
  std::string token;
  result->clear();
  while (std::getline(input, token, ',')) {
    double number;
    if (!Parse(Trim(token), &number)) return false;
    result->push_back(number);
  }
  return !result->empty() && value.back() != ',';
}

template <typename Params, typename Apply>
bool Load(const std::string& path, Params* params, std::string* error,
          Apply apply) {
  if (error) error->clear();
  if (!params) return false;
  std::ifstream input(path);
  if (!input) {
    if (error) *error = "Cannot open " + path;
    return false;
  }
  Params parsed = *params;
  std::string line;
  int number = 0;
  while (std::getline(input, line)) {
    ++number;
    line = Trim(line.substr(0, line.find('#')));
    if (line.empty()) continue;
    const auto split = line.find('=');
    if (split == std::string::npos ||
        !apply(Trim(line.substr(0, split)), Trim(line.substr(split + 1)),
               &parsed)) {
      if (error)
        *error =
            path + ":" + std::to_string(number) + " invalid parameter " + line;
      return false;
    }
  }
  if (input.bad()) {
    if (error) *error = "Cannot read " + path;
    return false;
  }
  *params = std::move(parsed);
  return true;
}

inline std::string Find(const std::string& file, std::string* error) {
  if (error) error->clear();
  std::string path;
  if (::autonomy::common::ResolveModuleConfPath("manipulation", file, &path))
    return path;
  const auto installed =
      std::filesystem::path(::autonomy::common::AutonomyWorkRoot()) /
      "share/automanip/conf" / file;
  std::error_code ec;
  if (std::filesystem::exists(installed, ec)) return installed.string();
  if (ec && error) *error = installed.string() + " " + ec.message();
  return {};
}

}  // namespace automanip::planner::optimizer_config
