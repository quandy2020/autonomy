/*
 * Copyright 2026 The Openbot Authors
 */
#include "backend/loop_closure/lidar/triangle_descriptor/binary_extractor.hpp"

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <map>
#include <utility>
#include <unordered_map>

#include "common/math/kdtree.hpp"

namespace argus {
namespace vxslam {
namespace loop_closure {
namespace triangle {
namespace {

void MergeGroup(const std::vector<TrianglePlane>& origin, int group_id,
                TrianglePlane* out) {
  bool first = true;
  for (const TrianglePlane& p : origin) {
    if (p.id != group_id) {
      continue;
    }
    if (first) {
      *out = p;
      first = false;
      continue;
    }
    const Eigen::Matrix3d P_PT1 =
        (out->covariance + out->center * out->center.transpose()) *
        out->points_size;
    const Eigen::Matrix3d P_PT2 =
        (p.covariance + p.center * p.center.transpose()) * p.points_size;
    const Eigen::Vector3d merge_center =
        (out->center * out->points_size + p.center * p.points_size) /
        (out->points_size + p.points_size);
    out->covariance = (P_PT1 + P_PT2) / (out->points_size + p.points_size) -
                      merge_center * merge_center.transpose();
    out->center = merge_center;
    out->points_size += p.points_size;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> saes(out->covariance);
    out->normal = saes.eigenvectors().col(0);
    out->radius = static_cast<float>(std::sqrt(saes.eigenvalues()[2]));
    out->d = static_cast<float>(-out->normal.dot(out->center));
    out->min_eigen_value = static_cast<float>(saes.eigenvalues()[0]);
  }
}

void AssignMergeIds(std::vector<TrianglePlane>* planes,
                    const TriangleConfig& cfg) {
  for (TrianglePlane& p : *planes) {
    p.id = 0;
  }
  int current_id = 1;
  for (int i = static_cast<int>(planes->size()) - 1; i > 0; --i) {
    for (int j = 0; j < i; ++j) {
      TrianglePlane& a = (*planes)[static_cast<size_t>(i)];
      TrianglePlane& b = (*planes)[static_cast<size_t>(j)];
      const Eigen::Vector3d normal_diff = a.normal - b.normal;
      const Eigen::Vector3d normal_add = a.normal + b.normal;
      const double dis1 = std::fabs(a.normal.dot(b.center) + a.d);
      const double dis2 = std::fabs(b.normal.dot(a.center) + b.d);
      if ((normal_diff.norm() < cfg.plane_merge_normal_thre ||
           normal_add.norm() < cfg.plane_merge_normal_thre) &&
          dis1 < cfg.plane_merge_dis_thre && dis2 < cfg.plane_merge_dis_thre) {
        if (a.id == 0 && b.id == 0) {
          a.id = current_id;
          b.id = current_id;
          ++current_id;
        } else if (a.id == 0 && b.id != 0) {
          a.id = b.id;
        } else if (a.id != 0 && b.id == 0) {
          b.id = a.id;
        }
      }
    }
  }
}

}  // namespace

void MergePlanes(const std::vector<TrianglePlane>& origin,
                 const TriangleConfig& cfg,
                 std::vector<TrianglePlane>* merged) {
  if (merged == nullptr) {
    return;
  }
  merged->clear();
  if (origin.empty()) {
    return;
  }
  if (origin.size() == 1) {
    *merged = origin;
    return;
  }
  std::vector<TrianglePlane> planes = origin;
  AssignMergeIds(&planes, cfg);
  std::vector<int> seen;
  for (size_t i = 0; i < planes.size(); ++i) {
    if (planes[i].id == 0) {
      merged->push_back(planes[i]);
      continue;
    }
    if (std::find(seen.begin(), seen.end(), planes[i].id) != seen.end()) {
      continue;
    }
    bool has_peer = false;
    for (size_t j = 0; j < planes.size(); ++j) {
      if (i != j && planes[j].id == planes[i].id) {
        has_peer = true;
        break;
      }
    }
    if (!has_peer) {
      continue;
    }
    TrianglePlane m;
    MergeGroup(planes, planes[i].id, &m);
    seen.push_back(planes[i].id);
    merged->push_back(m);
  }
}

void ExtractBinary(const Eigen::Vector3d& project_center,
                   const Eigen::Vector3d& project_normal,
                   const sensor::PointCloudXYZI& cloud,
                   const TriangleConfig& cfg,
                   std::vector<BinaryDescriptor>* binary_list) {
  if (binary_list == nullptr) {
    return;
  }
  binary_list->clear();
  const double binary_min_dis = cfg.summary_min_thre;
  const double resolution = cfg.proj_image_resolution;
  const double dis_threshold_min = cfg.proj_dis_min;
  const double dis_threshold_max = cfg.proj_dis_max;
  const double high_inc = cfg.proj_image_high_inc;
  const bool line_filter_enable = cfg.line_filter_enable != 0;
  const double A = project_normal[0];
  const double B = project_normal[1];
  const double C = project_normal[2];
  const double D =
      -(A * project_center[0] + B * project_center[1] + C * project_center[2]);

  Eigen::Vector3d x_axis(1, 1, 0);
  if (C != 0) {
    x_axis[2] = -(A + B) / C;
  } else if (B != 0) {
    x_axis[1] = -A / B;
  } else {
    x_axis[0] = 0;
    x_axis[1] = 1;
  }
  x_axis.normalize();
  Eigen::Vector3d y_axis = project_normal.cross(x_axis);
  y_axis.normalize();
  const double ax = x_axis[0], bx = x_axis[1], cx = x_axis[2];
  const double dx = -(ax * project_center[0] + bx * project_center[1] +
                      cx * project_center[2]);
  const double ay = y_axis[0], by = y_axis[1], cy = y_axis[2];
  const double dy = -(ay * project_center[0] + by * project_center[1] +
                      cy * project_center[2]);

  std::vector<Eigen::Vector2d> point_list_2d;
  std::vector<double> dis_list_2d;
  const double denom = A * A + B * B + C * C;
  for (const auto& pt : cloud.points) {
    const double x = pt.x, y = pt.y, z = pt.z;
    const double dis = std::fabs(x * A + y * B + z * C + D);
    if (dis < dis_threshold_min || dis > dis_threshold_max) {
      continue;
    }
    Eigen::Vector3d cur_project;
    cur_project[0] = (-A * (B * y + C * z + D) + x * (B * B + C * C)) / denom;
    cur_project[1] = (-B * (A * x + C * z + D) + y * (A * A + C * C)) / denom;
    cur_project[2] = (-C * (A * x + B * y + D) + z * (A * A + B * B)) / denom;
    const double project_x =
        cur_project[0] * ay + cur_project[1] * by + cur_project[2] * cy + dy;
    const double project_y =
        cur_project[0] * ax + cur_project[1] * bx + cur_project[2] * cx + dx;
    point_list_2d.emplace_back(project_x, project_y);
    dis_list_2d.push_back(dis);
  }
  if (point_list_2d.size() <= 5) {
    return;
  }
  double min_x = point_list_2d[0][0], max_x = min_x;
  double min_y = point_list_2d[0][1], max_y = min_y;
  for (const auto& pi : point_list_2d) {
    min_x = std::min(min_x, pi[0]);
    max_x = std::max(max_x, pi[0]);
    min_y = std::min(min_y, pi[1]);
    max_y = std::max(max_y, pi[1]);
  }
  constexpr int kSegBase = 5;
  const double segmen_len = kSegBase * resolution;
  const int x_segment_num = static_cast<int>((max_x - min_x) / segmen_len) + 1;
  const int y_segment_num = static_cast<int>((max_y - min_y) / segmen_len) + 1;
  const int x_axis_len =
      static_cast<int>((max_x - min_x) / resolution + kSegBase);
  const int y_axis_len =
      static_cast<int>((max_y - min_y) / resolution + kSegBase);
  if (x_axis_len <= 0 || y_axis_len <= 0 || x_axis_len > 2000 ||
      y_axis_len > 2000) {
    return;
  }

  const std::size_t ny = static_cast<std::size_t>(y_axis_len);
  const double bin_height = std::max(high_inc, 1e-6);
  const int bin_count = std::max(
      1, static_cast<int>((dis_threshold_max - dis_threshold_min) / bin_height));
  struct ProjectionCell {
    std::vector<bool> occupied_bins;
    int summary = 0;
    std::size_t points = 0;
    double sum_x = 0.0;
    double sum_y = 0.0;
  };
  const auto index = [ny](int x, int y) {
    return static_cast<std::size_t>(x) * ny + static_cast<std::size_t>(y);
  };
  // Allocate only for cells touched by the cloud. Empty projected space can
  // span the full grid when the scene contains a few distant returns.
  std::unordered_map<std::size_t, ProjectionCell> cells;
  cells.reserve(std::min(point_list_2d.size(),
                         static_cast<std::size_t>(x_axis_len) * ny));
  for (std::size_t i = 0; i < point_list_2d.size(); ++i) {
    const auto& point = point_list_2d[i];
    const int x = std::clamp(static_cast<int>((point.x() - min_x) / resolution),
                             0, x_axis_len - 1);
    const int y = std::clamp(static_cast<int>((point.y() - min_y) / resolution),
                             0, y_axis_len - 1);
    auto [it, inserted] = cells.try_emplace(index(x, y));
    auto& cell = it->second;
    if (inserted) {
      cell.occupied_bins.resize(static_cast<std::size_t>(bin_count));
    }
    const auto bin = static_cast<std::size_t>(std::clamp(
        static_cast<int>((dis_list_2d[i] - dis_threshold_min) / bin_height),
        0, bin_count - 1));
    if (!cell.occupied_bins[bin]) {
      cell.occupied_bins[bin] = true;
      ++cell.summary;
    }
    ++cell.points;
    cell.sum_x += point.x();
    cell.sum_y += point.y();
  }

  std::map<std::size_t, std::size_t> strongest_cell;
  for (const auto& [key, cell] : cells) {
    if (cell.summary < binary_min_dis) {
      continue;
    }
    const int sx = static_cast<int>(key / ny) / kSegBase;
    const int sy = static_cast<int>(key % ny) / kSegBase;
    if (sx >= x_segment_num || sy >= y_segment_num) {
      continue;
    }
    const auto segment = static_cast<std::size_t>(sx) * y_segment_num + sy;
    auto [best, inserted] = strongest_cell.try_emplace(segment, key);
    if (!inserted) {
      const int other = cells.at(best->second).summary;
      if (cell.summary > other || (cell.summary == other && key < best->second)) {
        best->second = key;
      }
    }
  }

  const auto summary_at = [&](int x, int y) -> double {
    const auto it = cells.find(index(x, y));
    return it == cells.end() ? 0.0 : it->second.summary;
  };
  const Eigen::Vector2i directions[] = {{0, 1}, {1, 0}, {1, 1}, {1, -1}};
  for (const auto& entry : strongest_cell) {
    const auto key = entry.second;
    const int px = static_cast<int>(key / ny);
    const int py = static_cast<int>(key % ny);
    if (px <= 0 || px >= x_axis_len - 1 || py <= 0 || py >= y_axis_len - 1) {
      continue;
    }
    auto& cell = cells.at(key);
    if (cfg.touch_filter_enable) {
      const auto touch_end = cell.occupied_bins.begin() +
          std::min<std::size_t>(4, cell.occupied_bins.size());
      if (std::find(cell.occupied_bins.begin(), touch_end, true) == touch_end) {
        continue;
      }
    }
    if (line_filter_enable) {
      const double center = cell.summary;
      const double threshold = center - 3.0;
      bool is_line = false;
      for (const auto& direction : directions) {
        const double d1 = summary_at(px + direction.x(), py + direction.y());
        const double d2 = summary_at(px - direction.x(), py - direction.y());
        if ((d1 >= threshold && d2 >= 0.5 * center) ||
            (d2 >= threshold && d1 >= 0.5 * center) ||
            (d1 >= threshold && d2 >= threshold)) {
          is_line = true;
          break;
        }
      }
      if (is_line) {
        continue;
      }
    }
    const double count = static_cast<double>(cell.points);
    BinaryDescriptor descriptor;
    descriptor.location = (cell.sum_y / count) * x_axis +
                          (cell.sum_x / count) * y_axis + project_center;
    descriptor.summary = static_cast<unsigned char>(std::min(255, cell.summary));
    descriptor.occupy_array = std::move(cell.occupied_bins);
    binary_list->push_back(std::move(descriptor));
  }
}

void NonMaxSuppress(std::vector<BinaryDescriptor>* binary_list,
                    const TriangleConfig& cfg) {
  if (binary_list == nullptr || binary_list->empty()) {
    return;
  }
  const double radius = cfg.non_max_suppression_radius;
  const double r2 = radius * radius;
  std::vector<bool> keep(binary_list->size(), true);
  for (size_t i = 0; i < binary_list->size(); ++i) {
    for (size_t j = 0; j < binary_list->size(); ++j) {
      if (i == j || !keep[i]) {
        continue;
      }
      if (((*binary_list)[i].location - (*binary_list)[j].location)
              .squaredNorm() > r2) {
        continue;
      }
      if ((*binary_list)[i].summary <= (*binary_list)[j].summary) {
        keep[i] = false;
      }
    }
  }
  std::vector<BinaryDescriptor> pass;
  for (size_t i = 0; i < keep.size(); ++i) {
    if (keep[i]) {
      pass.push_back((*binary_list)[i]);
    }
  }
  *binary_list = std::move(pass);
}

void ExtractCorners(const std::vector<TrianglePlane>& planes,
                    const sensor::PointCloudXYZI& cloud,
                    const TriangleConfig& cfg,
                    std::vector<BinaryDescriptor>* corners) {
  if (corners == nullptr) {
    return;
  }
  corners->clear();
  std::vector<TrianglePlane> merged;
  MergePlanes(planes, cfg, &merged);
  if (merged.empty() && !planes.empty()) {
    // Fallback like original: single horizontal plane.
    TrianglePlane p;
    p.normal = Eigen::Vector3d(0, 0, 1);
    p.center = Eigen::Vector3d(cloud.points[0].x, cloud.points[0].y,
                               cloud.points[0].z);
    merged.push_back(p);
  }
  std::sort(merged.begin(), merged.end(),
            [](const TrianglePlane& a, const TrianglePlane& b) {
              return a.points_size > b.points_size;
            });

  std::vector<BinaryDescriptor> temp;
  Eigen::Vector3d last_normal = Eigen::Vector3d::Zero();
  int useful_proj_num = 0;
  for (const TrianglePlane& pl : merged) {
    if ((pl.normal - last_normal).norm() < 0.3 ||
        (pl.normal + last_normal).norm() > 0.3) {
      last_normal = pl.normal;
      ++useful_proj_num;
      std::vector<BinaryDescriptor> prep;
      ExtractBinary(pl.center, pl.normal, cloud, cfg, &prep);
      temp.insert(temp.end(), prep.begin(), prep.end());
      if (useful_proj_num == cfg.proj_plane_num) {
        break;
      }
    }
  }
  NonMaxSuppress(&temp, cfg);
  if (static_cast<int>(temp.size()) <= cfg.useful_corner_num) {
    *corners = std::move(temp);
  } else {
    std::sort(temp.begin(), temp.end(),
              [](const BinaryDescriptor& a, const BinaryDescriptor& b) {
                return a.summary > b.summary;
              });
    corners->assign(temp.begin(), temp.begin() + cfg.useful_corner_num);
  }
}

void GenerateStdFromBinary(const std::vector<BinaryDescriptor>& corners,
                           int frame_id, const TriangleConfig& cfg,
                           std::vector<TriangleDescriptor>* stds) {
  if (stds == nullptr || corners.size() < 3) {
    return;
  }
  stds->clear();
  std::vector<Eigen::Vector3d> pts;
  pts.reserve(corners.size());
  for (const auto& c : corners) {
    pts.push_back(c.location);
  }
  math::KdTree kd;
  kd.SetInput(pts);
  const int K = std::min(static_cast<int>(cfg.descriptor_near_num),
                         static_cast<int>(pts.size()));
  std::unordered_map<int64_t, bool> feat_map;
  for (size_t i = 0; i < pts.size(); ++i) {
    std::vector<int> idx;
    std::vector<float> dist2;
    if (kd.NearestKSearch(pts[i], K, &idx, &dist2) < 3) {
      continue;
    }
    for (int m = 1; m < K - 1; ++m) {
      for (int n = m + 1; n < K; ++n) {
        const Eigen::Vector3d& p1 = pts[i];
        const Eigen::Vector3d& p2 =
            pts[static_cast<size_t>(idx[static_cast<size_t>(m)])];
        const Eigen::Vector3d& p3 =
            pts[static_cast<size_t>(idx[static_cast<size_t>(n)])];
        Eigen::Vector3d sides((p1 - p2).norm(), (p1 - p3).norm(),
                              (p2 - p3).norm());
        if (sides[0] > cfg.descriptor_max_len ||
            sides[1] > cfg.descriptor_max_len ||
            sides[2] > cfg.descriptor_max_len ||
            sides[0] < cfg.descriptor_min_len ||
            sides[1] < cfg.descriptor_min_len ||
            sides[2] < cfg.descriptor_min_len) {
          continue;
        }
        // Canonicalize side order with corresponding vertices.
        Eigen::Vector3d A = p1, B = p2, C = p3;
        if (sides[0] > sides[1]) {
          std::swap(sides[0], sides[1]);
          std::swap(B, C);
        }
        if (sides[1] > sides[2]) {
          std::swap(sides[1], sides[2]);
          std::swap(A, B);
        }
        if (sides[0] > sides[1]) {
          std::swap(sides[0], sides[1]);
          std::swap(B, C);
        }
        if (std::fabs(sides[2] - (sides[0] + sides[1])) < 0.2) {
          continue;
        }
        const float scale = 1.0f / std::max(1e-6f, cfg.std_side_resolution);
        const int64_t ha = static_cast<int64_t>(
            std::round(sides[0] / cfg.std_side_resolution));
        const int64_t hb = static_cast<int64_t>(
            std::round(sides[1] / cfg.std_side_resolution));
        const int64_t hc = static_cast<int64_t>(
            std::round(sides[2] / cfg.std_side_resolution));
        const int64_t key = ((ha * 116101) + hb) * 116101 + hc;
        if (feat_map.count(key)) {
          continue;
        }
        feat_map[key] = true;
        TriangleDescriptor s;
        s.triangle = sides * static_cast<double>(scale);
        s.center = (A + B + C) / 3.0;
        s.frame_number = frame_id;
        s.binary_a.location = A;
        s.binary_b.location = B;
        s.binary_c.location = C;
        // Attach occupy arrays when available.
        auto fill_bin = [&](BinaryDescriptor* dst, const Eigen::Vector3d& loc) {
          for (const auto& c : corners) {
            if ((c.location - loc).norm() < 1e-3) {
              *dst = c;
              dst->location = loc;
              return;
            }
          }
          dst->location = loc;
        };
        fill_bin(&s.binary_a, A);
        fill_bin(&s.binary_b, B);
        fill_bin(&s.binary_c, C);
        stds->push_back(s);
      }
    }
  }
}

}  // namespace triangle
}  // namespace loop_closure
}  // namespace vxslam
}  // namespace argus
