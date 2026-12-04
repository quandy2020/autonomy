/* Copyright 2026 The Openbot Authors. */
/** @file contour_polygon.cpp
 * @brief Costmap boundary tracing and polygon-level free-space checks.
 */
#include "autonomy/planning/planner/vista/contour_polygon.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <cstdio>
#include <set>
#include <stdexcept>
#include <utility>

namespace autonomy::planning::planner::vista {
namespace {

using Corner = std::pair<int, int>;
using CornerSet = std::set<Corner>;
using CornerOrder = std::map<Corner, std::vector<Corner>>;

/** @brief Clamp a world coordinate to the map lattice before integer conversion. */
int CellCoordinate(double world, double origin, double resolution, int count) {
    const long double cell = std::floor((static_cast<long double>(world) - origin) / resolution);
    if (cell <= 0) return 0;
    if (cell >= count - 1) return count - 1;
    return static_cast<int>(cell);
}

/** @brief 4-connected occupied component labels, keyed by minimum linear cell index. */
std::vector<std::uint64_t> LabelComponents(const autonomy::navigation::GridMap& map) {
    const int width = map.width();
    const int height = map.height();
    std::vector<std::uint64_t> labels(static_cast<std::size_t>(width) * height, 0);
    std::vector<int> queue;
    queue.reserve(256);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int start = y * width + x;
            if (labels[start] || map.At(x, y).state != autonomy::navigation::CellState::kOccupied) {
                continue;
            }
            queue.clear();
            queue.push_back(start);
            labels[start] = 1;
            std::uint64_t minimum = static_cast<std::uint64_t>(start);
            for (std::size_t head = 0; head < queue.size(); ++head) {
                const int cell = queue[head];
                const int cx = cell % width;
                const int cy = cell / width;
                const int dx[4] = {1, -1, 0, 0};
                const int dy[4] = {0, 0, 1, -1};
                for (int k = 0; k < 4; ++k) {
                    const int nx = cx + dx[k];
                    const int ny = cy + dy[k];
                    if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
                    const int next = ny * width + nx;
                    if (labels[next] ||
                        map.At(nx, ny).state != autonomy::navigation::CellState::kOccupied) {
                        continue;
                    }
                    labels[next] = 1;
                    queue.push_back(next);
                    minimum = std::min(minimum, static_cast<std::uint64_t>(next));
                }
            }
            // Component zero is the "unlabelled" sentinel, so shift every id by
        // one. The padded border component otherwise becomes invisible.
        for (int cell : queue) labels[cell] = minimum + 1;
        }
    }
    return labels;
}

/** @brief Add one oriented cell side to the boundary graph. */
void AddSide(CornerOrder* order, const Corner& from, const Corner& to) {
    (*order)[from].push_back(to);
}

/** @brief Build the oriented boundary of one 4-connected obstacle component. */
CornerOrder BuildBoundary(const autonomy::navigation::GridMap& map,
                          const std::vector<std::uint64_t>& labels,
                          std::uint64_t id) {
    CornerOrder order;
    const int width = map.width();
    const int height = map.height();
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (labels[static_cast<std::size_t>(y) * width + x] != id) continue;
            const Corner bottom_left{x, y};
            const Corner bottom_right{x + 1, y};
            const Corner top_right{x + 1, y + 1};
            const Corner top_left{x, y + 1};
            if (y == 0 ||
                labels[static_cast<std::size_t>(y - 1) * width + x] != id) {
                AddSide(&order, bottom_left, bottom_right);
            }
            if (x + 1 >= width ||
                labels[static_cast<std::size_t>(y) * width + (x + 1)] != id) {
                AddSide(&order, bottom_right, top_right);
            }
            if (y + 1 >= height ||
                labels[static_cast<std::size_t>(y + 1) * width + x] != id) {
                AddSide(&order, top_right, top_left);
            }
            if (x == 0 ||
                labels[static_cast<std::size_t>(y) * width + (x - 1)] != id) {
                AddSide(&order, top_left, bottom_left);
            }
        }
    }
    return order;
}

/** @brief Resample a closed polygon at a uniform arc-length step. */
std::vector<Pose2d> ResampleClosed(const std::vector<Pose2d>& polygon, double step) {
    std::vector<Pose2d> result;
    if (polygon.size() < 2 || step <= 1e-9) return polygon;
    // Anchor the walk at the lexicographically smallest vertex so the sample
    // phase does not rotate when a contour is re-extracted.
    std::size_t anchor = 0;
    for (std::size_t i = 1; i < polygon.size(); ++i) {
        if (polygon[i].x < polygon[anchor].x - 1e-9 ||
            (std::abs(polygon[i].x - polygon[anchor].x) <= 1e-9 &&
             polygon[i].y < polygon[anchor].y)) {
            anchor = i;
        }
    }
    double carry = 0.0;
    for (std::size_t offset = 0; offset < polygon.size(); ++offset) {
        const std::size_t i = (anchor + offset) % polygon.size();
        const Pose2d& a = polygon[i];
        const Pose2d& b = polygon[(i + 1) % polygon.size()];
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        if (length <= 1e-12) continue;
        double position = step - carry;
        while (position <= length) {
            const double ratio = position / length;
            result.push_back({a.x + (b.x - a.x) * ratio, a.y + (b.y - a.y) * ratio, 0.0});
            position += step;
        }
        carry = length - (position - step);
    }
    return result;
}

double PointLineDistance(const Pose2d& p, const Pose2d& a, const Pose2d& b) {
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length = std::hypot(dx, dy);
    if (length <= 1e-12) return std::hypot(p.x - a.x, p.y - a.y);
    return std::abs(dy * p.x - dx * p.y + b.x * a.y - b.y * a.x) / length;
}

/** @brief Ramer-Douglas-Peucker simplification for a closed boundary. */
std::vector<Pose2d> Simplify(const std::vector<Pose2d>& points, double epsilon) {
    if (points.size() < 4) return points;
    std::vector<bool> keep(points.size(), false);
    keep.front() = keep.back() = true;
    std::vector<std::pair<std::size_t, std::size_t>> stack{{0, points.size() - 1}};
    while (!stack.empty()) {
        const auto [first, last] = stack.back();
        stack.pop_back();
        double maximum = 0;
        std::size_t index = first;
        for (std::size_t i = first + 1; i < last; ++i) {
            const double distance = PointLineDistance(points[i], points[first], points[last]);
            if (distance > maximum) {
                maximum = distance;
                index = i;
            }
        }
        if (maximum > epsilon && index > first && index < last) {
            keep[index] = true;
            stack.push_back({first, index});
            stack.push_back({index, last});
        }
    }
    std::vector<Pose2d> result;
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (keep[i]) result.push_back(points[i]);
    }
    return result;
}

double SignedArea(const std::vector<Pose2d>& polygon) {
    double area = 0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1) % polygon.size()];
        area += a.x * b.y - b.x * a.y;
    }
    return area * 0.5;
}

bool Collinear(const Pose2d& a, const Pose2d& b, const Pose2d& c) {
    return std::abs((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)) < 1e-9;
}

/** @brief Remove duplicate and collinear vertices from a closed boundary. */
std::vector<Pose2d> CleanPolygon(std::vector<Pose2d> polygon) {
    if (polygon.size() > 1 &&
        std::hypot(polygon.front().x - polygon.back().x,
                   polygon.front().y - polygon.back().y) < 1e-9) {
        polygon.pop_back();
    }
    if (polygon.size() < 3) return {};
    bool changed = true;
    while (changed && polygon.size() >= 3) {
        changed = false;
        for (std::size_t i = 0; i < polygon.size(); ++i) {
            const auto& a = polygon[(i + polygon.size() - 1) % polygon.size()];
            const auto& b = polygon[i];
            const auto& c = polygon[(i + 1) % polygon.size()];
            if (Collinear(a, b, c)) {
                polygon.erase(polygon.begin() + static_cast<std::ptrdiff_t>(i));
                changed = true;
                break;
            }
        }
    }
    return polygon.size() >= 3 ? polygon : std::vector<Pose2d>{};
}

Bounds2d PolygonBounds(const std::vector<Pose2d>& polygon) {
    Bounds2d bounds{std::numeric_limits<double>::infinity(),
                    std::numeric_limits<double>::infinity(),
                    -std::numeric_limits<double>::infinity(),
                    -std::numeric_limits<double>::infinity()};
    for (const auto& point : polygon) {
        bounds.min_x = std::min(bounds.min_x, point.x);
        bounds.min_y = std::min(bounds.min_y, point.y);
        bounds.max_x = std::max(bounds.max_x, point.x);
        bounds.max_y = std::max(bounds.max_y, point.y);
    }
    return bounds;
}

double Perimeter(const std::vector<Pose2d>& polygon) {
    double length = 0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1) % polygon.size()];
        length += std::hypot(b.x - a.x, b.y - a.y);
    }
    return length;
}

bool BoundsOverlap(const Bounds2d& a, const Bounds2d& b) {
    return a.max_x >= b.min_x && a.min_x <= b.max_x &&
           a.max_y >= b.min_y && a.min_y <= b.max_y;
}

}  // namespace

bool PointInPolygon(const std::vector<Pose2d>& polygon, const Pose2d& point) {
    if (polygon.size() < 3) return false;
    bool inside = false;
    for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        const bool crosses = ((a.y > point.y) != (b.y > point.y)) &&
            (point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x);
        if (crosses) inside = !inside;
    }
    return inside;
}

bool SegmentIntersectsPolygon(const Pose2d& from, const Pose2d& to,
                              const std::vector<Pose2d>& polygon) {
    if (polygon.size() < 3) return false;
    const double dx = to.x - from.x;
    const double dy = to.y - from.y;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const auto& a = polygon[i];
        const auto& b = polygon[(i + 1) % polygon.size()];
        const double ex = b.x - a.x;
        const double ey = b.y - a.y;
        const double denominator = dx * ey - dy * ex;
        const double qx = a.x - from.x;
        const double qy = a.y - from.y;
        if (std::abs(denominator) < 1e-12) {
            if (std::abs(qx * dy - qy * dx) < 1e-9 && qx * dx + qy * dy >= 0 &&
                qx * dx + qy * dy <= dx * dx + dy * dy) {
                return true;
            }
            continue;
        }
        const double t = (qx * ey - qy * ex) / denominator;
        const double u = (qx * dy - qy * dx) / denominator;
        if (t >= -1e-9 && t <= 1.0 + 1e-9 && u >= -1e-9 && u <= 1.0 + 1e-9) {
            return true;
        }
    }
    return false;
}

bool SegmentClearOfPolygons(const Pose2d& from, const Pose2d& to,
                            const std::map<std::uint64_t, ContourPolygon>& polygons,
                            const autonomy::navigation::GridMap& map,
                            bool allow_unknown, bool check_lattice) {
    if (!std::isfinite(from.x) || !std::isfinite(from.y) ||
        !std::isfinite(to.x) || !std::isfinite(to.y)) {
        return false;
    }
    for (const auto& entry : polygons) {
        const auto& polygon = entry.second.vertices;
        if (polygon.size() < 3) continue;
        if (PointInPolygon(polygon, from) || PointInPolygon(polygon, to)) return false;
        if (SegmentIntersectsPolygon(from, to, polygon)) return false;
    }
    const double distance = std::hypot(to.x - from.x, to.y - from.y);
    const double resolution = map.resolution();
    const int samples = std::max(1, static_cast<int>(std::ceil(distance / resolution)));
    for (int i = 0; i <= samples; ++i) {
        const double ratio = samples == 0 ? 0.0 : static_cast<double>(i) / samples;
        const double x = from.x + (to.x - from.x) * ratio;
        const double y = from.y + (to.y - from.y) * ratio;
        const int cx = static_cast<int>(std::floor((x - map.origin_x()) / resolution));
        const int cy = static_cast<int>(std::floor((y - map.origin_y()) / resolution));
        if (!map.Contains(cx, cy)) return false;
        const auto state = map.At(cx, cy).state;
        if (state == autonomy::navigation::CellState::kOccupied) return false;
        if (state == autonomy::navigation::CellState::kUnknown && !allow_unknown) return false;
    }
    return true;
}

ContourMap ContourPolygonExtractor::Extract(const perception::MapReadView& view,
                                            const std::vector<Bounds2d>& regions,
                                            const EdgeValidator& validator,
                                            const std::optional<Pose2d>& robot,
                                            double simplify_epsilon,
                                            int dilation_cells,
                                            bool add_window_boundary) const {
    ContourMap result;
    if (!view.grid) return result;
    const auto& map = *view.grid;
    // FAR's contour image inflates points and blurs them, which closes small
    // gaps between wall segments before findContours. Dilate the lattice copy
    // so a partially observed room still forms an enclosing contour.
    std::optional<autonomy::navigation::GridMap> padded;
    const autonomy::navigation::GridMap* base = &map;
    if (robot && add_window_boundary) {
        // FAR closes wall contours against the image border. Padding the
        // lattice with one occupied ring reproduces that closure so a wall
        // chain reaching the window edge still forms an enclosing contour.
        padded.emplace(map.width() + 2, map.height() + 2, map.resolution(),
                       map.origin_x() - map.resolution(),
                       map.origin_y() - map.resolution(), map.frame_id());
        padded->Fill({autonomy::navigation::CellState::kOccupied, 0.0});
        for (int y = 0; y < map.height(); ++y) {
            for (int x = 0; x < map.width(); ++x) padded->Set(x + 1, y + 1, map.At(x, y));
        }
        base = &*padded;
    }
    std::optional<autonomy::navigation::GridMap> dilated;
    const autonomy::navigation::GridMap* traced = base;
    if (dilation_cells > 0) {
        dilated.emplace(base->width(), base->height(), base->resolution(),
                        base->origin_x(), base->origin_y(), base->frame_id());
        *dilated = *base;
        for (int y = 0; y < base->height(); ++y) {
            for (int x = 0; x < base->width(); ++x) {
                if (base->At(x, y).state != autonomy::navigation::CellState::kOccupied) continue;
                for (int dy = -dilation_cells; dy <= dilation_cells; ++dy) {
                    for (int dx = -dilation_cells; dx <= dilation_cells; ++dx) {
                        const int nx = x + dx;
                        const int ny = y + dy;
                        if (!base->Contains(nx, ny)) continue;
                        dilated->Set(nx, ny, {autonomy::navigation::CellState::kOccupied, 0.0});
                    }
                }
            }
        }
        traced = &*dilated;
    }
    const auto labels = LabelComponents(*traced);
    const double resolution = map.resolution();
    const double epsilon = simplify_epsilon > 0.0 ? simplify_epsilon
                                                   : std::max(1e-6, resolution * 0.25);
    const double pillar_perimeter = 8.0 * (validator.safety().options().robot_radius +
                                            validator.safety().options().horizontal_margin);
    std::set<std::uint64_t> active;
    // labels follow the traced lattice, which may be padded one cell around
    // the map; using the unpadded width here misaligned every lookup.
    for (int y = 0; y < traced->height(); ++y) {
        for (int x = 0; x < traced->width(); ++x) {
            const auto id = labels[static_cast<std::size_t>(y) * traced->width() + x];
            if (id) active.insert(id);
        }
    }
    for (const auto id : active) {
        auto order = BuildBoundary(*traced, labels, id);
        if (order.empty()) continue;
        // Trace all closed loops of this component. Diagonal contacts can
        // produce more than one loop; each is kept as a separate polygon.
        while (!order.empty()) {
            Corner start = order.begin()->first;
            std::vector<Corner> loop;
            Corner current = start;
            Corner previous = start;
            bool closed = false;
            const std::size_t max_steps = order.size() + 4;
            for (std::size_t guard = 0; guard < max_steps; ++guard) {
                auto it = order.find(current);
                if (it == order.end() || it->second.empty()) break;
                auto& candidates = it->second;
                std::size_t choice = 0;
                if (candidates.size() > 1 && current != start) {
                    const double in_x = current.first - previous.first;
                    const double in_y = current.second - previous.second;
                    double best = -std::numeric_limits<double>::infinity();
                    for (std::size_t i = 0; i < candidates.size(); ++i) {
                        const double out_x = candidates[i].first - current.first;
                        const double out_y = candidates[i].second - current.second;
                        const double cross = in_x * out_y - in_y * out_x;
                        if (cross > best) {
                            best = cross;
                            choice = i;
                        }
                    }
                }
                const Corner next = candidates[choice];
                candidates.erase(candidates.begin() + static_cast<std::ptrdiff_t>(choice));
                if (candidates.empty()) order.erase(it);
                loop.push_back(current);
                previous = current;
                current = next;
                if (current == start) {
                    closed = true;
                    break;
                }
            }
            if (!closed || loop.size() < 3) continue;
            std::vector<Pose2d> world;
            world.reserve(loop.size() + 1);
            for (const auto& corner : loop) {
                world.push_back({map.origin_x() + corner.first * resolution,
                                 map.origin_y() + corner.second * resolution, 0.0});
            }
            world.push_back(world.front());
            auto simplified = loop.size() <= 4 ? world : Simplify(world, epsilon);
            auto cleaned = CleanPolygon(std::move(simplified));
            if (cleaned.size() < 3) continue;
            const bool hole = SignedArea(cleaned) < 0;
            if (hole) std::reverse(cleaned.begin(), cleaned.end());

            const auto bounds = PolygonBounds(cleaned);
            if (!regions.empty()) {
                bool intersects = false;
                for (const auto& region : regions) {
                    if (BoundsOverlap(bounds, region)) {
                        intersects = true;
                        break;
                    }
                }
                if (!intersects) continue;
            }
            ContourPolygon polygon;
            polygon.id = id;
            polygon.vertices = std::move(cleaned);
            polygon.bounds = bounds;
            polygon.perimeter = Perimeter(polygon.vertices);
            polygon.pillar = polygon.perimeter <= pillar_perimeter;
            polygon.hole = hole;
            polygon.robot_inside = robot && PointInPolygon(polygon.vertices, *robot);
            // FAR ContourDetector::TopoFilterContours keeps only contours that
            // enclose the robot; a free-standing obstacle is left to the local
            // execution layer. Window-boundary contours stay because they carry
            // the mapped edge rather than an obstacle interior.
            const double bounds_epsilon = 1e-9;
            const bool touches_boundary =
                polygon.bounds.min_x <= map.origin_x() + bounds_epsilon ||
                polygon.bounds.min_y <= map.origin_y() + bounds_epsilon ||
                polygon.bounds.max_x >= map.origin_x() +
                    map.width() * map.resolution() - bounds_epsilon ||
                polygon.bounds.max_y >= map.origin_y() +
                    map.height() * map.resolution() - bounds_epsilon;
            if (robot && !polygon.robot_inside && !touches_boundary) continue;
            result.polygons.push_back(std::move(polygon));
        }
    }
    if (simplify_epsilon > 0.0) {
        // FAR's blurred image contour carries vertices every
        // 1.5 * resize_ratio * voxel. Resample every retained polygon,
        // including the padded window boundary, at that spacing.
        for (auto& polygon : result.polygons) {
            auto resampled = ResampleClosed(polygon.vertices, simplify_epsilon);
            if (resampled.size() < 3) continue;
            polygon.vertices = std::move(resampled);
            polygon.perimeter = Perimeter(polygon.vertices);
        }
    }
    return result;
}

}  // namespace autonomy::planning::planner::vista
