// Copyright 2026 The Openbot Authors
#include "automanip/planner/ompl/persistent_roadmap.hpp"

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>

namespace automanip {
namespace planner {
namespace {
constexpr std::size_t kMaxBytes = 64 * 1024 * 1024;

bool Fits(std::size_t n, std::size_t m, std::size_t dimension) {
  return dimension && n && n <= 100000 && n <= 2000000 / dimension &&
         m <= 1000000;
}

std::string Header(const RoadmapFile& file) {
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << "AUTOMANIP_ROADMAP_V1 " << std::quoted(file.planner) << ' '
      << std::quoted(file.group);
  for (const auto& name : file.joints) out << ' ' << std::quoted(name);
  return out.str();
}

bool ValidEdges(const PersistentRoadmap& graph) {
  for (const auto& [a, b] : graph.edges)
    if (a >= b || b >= graph.vertices.size()) return false;
  return std::adjacent_find(graph.edges.begin(), graph.edges.end(),
                            std::greater_equal<>()) == graph.edges.end();
}
}  // namespace

bool RoadmapFile::Load(PersistentRoadmap* graph, std::string* error) const {
  if (!graph || !error) return false;
  *error = "Cannot read OMPL roadmap " + path;
  std::error_code ec;
  const auto status = std::filesystem::symlink_status(path, ec);
  if (status.type() == std::filesystem::file_type::not_found) {
    *graph = {};
    error->clear();
    return true;
  }
  if (ec || !std::filesystem::is_regular_file(status) ||
      std::filesystem::file_size(path, ec) > kMaxBytes || ec)
    return false;
  std::ifstream in(path);
  in.imbue(std::locale::classic());
  std::string header;
  if (!std::getline(in, header) || header != Header(*this)) {
    *error = "Incompatible OMPL roadmap header " + path;
    return false;
  }
  *error = "Malformed OMPL roadmap " + path;
  std::size_t n, m;
  if (!(in >> n >> m) || !Fits(n, m, joints.size())) return false;
  PersistentRoadmap parsed;
  parsed.vertices.resize(n, std::vector<double>(joints.size()));
  for (auto& vertex : parsed.vertices)
    for (auto& q : vertex)
      if (!(in >> q) || !std::isfinite(q)) return false;
  parsed.edges.resize(m);
  for (auto& [a, b] : parsed.edges)
    if (!(in >> a >> b)) return false;
  if (!ValidEdges(parsed) || !(in >> std::ws).eof() || in.bad()) return false;
  *graph = std::move(parsed);
  error->clear();
  return true;
}

bool RoadmapFile::Store(const PersistentRoadmap& graph,
                        std::string* error) const {
  if (!error) return false;
  *error = "Invalid or oversized OMPL roadmap " + path;
  if (!Fits(graph.vertices.size(), graph.edges.size(), joints.size()) ||
      !ValidEdges(graph))
    return false;
  std::ostringstream out;
  out.imbue(std::locale::classic());
  out << Header(*this) << '\n'
      << graph.vertices.size() << ' ' << graph.edges.size() << '\n'
      << std::setprecision(std::numeric_limits<double>::max_digits10);
  for (const auto& vertex : graph.vertices) {
    if (vertex.size() != joints.size()) return false;
    for (double q : vertex) {
      if (!std::isfinite(q)) return false;
      out << q << ' ';
    }
    out << '\n';
  }
  for (const auto& [a, b] : graph.edges) out << a << ' ' << b << '\n';
  if (!out || static_cast<std::streamoff>(out.tellp()) >
                  static_cast<std::streamoff>(kMaxBytes))
    return false;
  // A reader sees either the last complete graph or the new one.
  *error = "Cannot publish OMPL roadmap " + path;
  const auto bytes = out.str();
  std::string tmp = path + ".XXXXXX";
  const int fd = ::mkstemp(tmp.data());
  if (fd < 0) return false;
  std::size_t offset = 0;
  while (offset < bytes.size()) {
    const auto wrote =
        ::write(fd, bytes.data() + offset, bytes.size() - offset);
    if (wrote <= 0) break;
    offset += wrote;
  }
  if (::close(fd) != 0 || offset != bytes.size() ||
      std::rename(tmp.c_str(), path.c_str()) != 0) {
    std::remove(tmp.c_str());
    return false;
  }
  error->clear();
  return true;
}
}  // namespace planner
}  // namespace automanip
