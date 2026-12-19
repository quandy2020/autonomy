// Copyright 2026 The Openbot Authors
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace automanip {
namespace planner {

// Only geometry survives a query. Never persist validity, query endpoints as
// start/goal labels, objective costs, or pointers to the previous scene.
struct PersistentRoadmap {
  std::vector<std::vector<double>> vertices;
  std::vector<std::pair<unsigned, unsigned>> edges;
};

struct RoadmapFile {
  std::string path;
  std::string planner;
  std::string group;
  std::vector<std::string> joints;

  // A missing file starts a new graph. Malformed or incompatible files fail
  // without replacing either the caller's graph or the file.
  bool Load(PersistentRoadmap* graph, std::string* error) const;
  bool Store(const PersistentRoadmap& graph, std::string* error) const;
};

}  // namespace planner
}  // namespace automanip
