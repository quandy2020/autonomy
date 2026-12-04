// Copyright 2026 The Openbot Authors.

#include "autonomy/perception/room_segmentation/map_structure.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <set>
#include <unordered_map>
#include <utility>
#include <vector>

namespace autonomy {
namespace perception {
namespace room_segmentation {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct Point2d {
    double x = 0.0;
    double y = 0.0;
};

double AngularDistance(double left, double right) {
    double difference = std::fmod(std::abs(left - right), 180.0);
    return std::min(difference, 180.0 - difference);
}

double PerpendicularDistance(const Point2d& point, const Point2d& start,
                             const Point2d& end) {
    const double dx = end.x - start.x;
    const double dy = end.y - start.y;
    const double length = std::hypot(dx, dy);
    if (length < 1e-9) {
        return std::hypot(point.x - start.x, point.y - start.y);
    }
    return std::abs(dx * (point.y - start.y) - dy * (point.x - start.x)) /
           length;
}

void SimplifyOpen(const std::vector<Point2d>& points, double epsilon,
                  std::vector<Point2d>* output) {
    if (points.size() < 3) {
        *output = points;
        return;
    }
    std::vector<uint8_t> keep(points.size(), 0);
    keep.front() = 1;
    keep.back() = 1;
    std::vector<std::pair<size_t, size_t>> stack;
    stack.emplace_back(0, points.size() - 1);
    while (!stack.empty()) {
        const auto [first, last] = stack.back();
        stack.pop_back();
        if (last <= first + 1) {
            continue;
        }
        double best = -1.0;
        size_t best_index = first;
        for (size_t index = first + 1; index < last; ++index) {
            const double distance =
                PerpendicularDistance(points[index], points[first],
                                      points[last]);
            if (distance > best) {
                best = distance;
                best_index = index;
            }
        }
        if (best > epsilon) {
            keep[best_index] = 1;
            stack.emplace_back(first, best_index);
            stack.emplace_back(best_index, last);
        }
    }
    output->clear();
    output->reserve(points.size());
    for (size_t index = 0; index < points.size(); ++index) {
        if (keep[index] != 0) {
            output->push_back(points[index]);
        }
    }
}

std::vector<Point2d> SimplifyClosed(const std::vector<Point2d>& points,
                                    double epsilon) {
    if (points.size() < 4) {
        return points;
    }
    size_t split = 1;
    double farthest = -1.0;
    for (size_t index = 1; index < points.size(); ++index) {
        const double distance =
            std::hypot(points[index].x - points.front().x,
                       points[index].y - points.front().y);
        if (distance > farthest) {
            farthest = distance;
            split = index;
        }
    }
    if (split <= 1 || split + 1 >= points.size()) {
        split = points.size() / 2;
    }
    std::vector<Point2d> first(points.begin(), points.begin() + split + 1);
    std::vector<Point2d> second(points.begin() + split, points.end());
    second.push_back(points.front());
    std::vector<Point2d> simplified_first;
    std::vector<Point2d> simplified_second;
    SimplifyOpen(first, epsilon, &simplified_first);
    SimplifyOpen(second, epsilon, &simplified_second);
    if (simplified_first.size() > 1) {
        simplified_first.pop_back();
    }
    if (simplified_second.size() > 1) {
        simplified_second.pop_back();
    }
    simplified_first.insert(simplified_first.end(), simplified_second.begin(),
                            simplified_second.end());
    return simplified_first.size() >= 3 ? simplified_first : points;
}

template <typename PointType>
double PolygonArea(const std::vector<PointType>& points) {
    if (points.size() < 3) {
        return 0.0;
    }
    double area = 0.0;
    for (size_t index = 0; index < points.size(); ++index) {
        const auto& current = points[index];
        const auto& next = points[(index + 1) % points.size()];
        area += current.x * next.y - next.x * current.y;
    }
    return std::abs(area) * 0.5;
}

std::vector<std::pair<int, int>> LineOffsets(double angle, int length) {
    const double radians = angle * kPi / 180.0;
    const double dx = std::cos(radians);
    const double dy = std::sin(radians);
    const double half = (length - 1) / 2.0;
    std::set<std::pair<int, int>> unique;
    for (int step = 0; step < length; ++step) {
        const double offset =
            length > 1 ? -half + step * (length - 1.0) / (length - 1) : 0.0;
        unique.emplace(static_cast<int>(std::lround(offset * dy)),
                       static_cast<int>(std::lround(offset * dx)));
    }
    return std::vector<std::pair<int, int>>(unique.begin(), unique.end());
}

std::vector<double> DominantDirections(const std::vector<int>& occupied_indices,
                                       int width, int max_directions) {
    std::vector<std::pair<int, int>> points;
    points.reserve(occupied_indices.size());
    for (const int index : occupied_indices) {
        points.emplace_back(index % width, index / width);
    }
    if (points.size() < 32) {
        return {0.0, 90.0};
    }

    constexpr int kSamples = 360;
    std::vector<double> scores(kSamples, 0.0);
    for (int sample = 0; sample < kSamples; ++sample) {
        const double radians = sample * 0.5 * kPi / 180.0;
        const double sin_value = std::sin(radians);
        const double cos_value = std::cos(radians);
        std::unordered_map<int, int> histogram;
        histogram.reserve(points.size() * 2);
        for (const auto& [x, y] : points) {
            const int projection = static_cast<int>(
                std::lround(-x * sin_value + y * cos_value));
            ++histogram[projection];
        }
        double score = 0.0;
        for (const auto& entry : histogram) {
            score += static_cast<double>(entry.second) * entry.second;
        }
        scores[sample] = score / static_cast<double>(points.size());
    }

    // Circular [1,2,3,2,1] smoothing.
    std::vector<double> smoothed(kSamples, 0.0);
    for (int sample = 0; sample < kSamples; ++sample) {
        smoothed[sample] =
            (scores[(sample - 2 + kSamples) % kSamples] +
             2.0 * scores[(sample - 1 + kSamples) % kSamples] +
             3.0 * scores[sample] +
             2.0 * scores[(sample + 1) % kSamples] +
             scores[(sample + 2) % kSamples]) /
            9.0;
    }

    std::vector<std::pair<double, double>> peaks;
    for (int sample = 0; sample < kSamples; ++sample) {
        const double left = smoothed[(sample - 1 + kSamples) % kSamples];
        const double right = smoothed[(sample + 1) % kSamples];
        if (smoothed[sample] >= left && smoothed[sample] >= right) {
            peaks.emplace_back(smoothed[sample], sample * 0.5);
        }
    }
    std::sort(peaks.begin(), peaks.end(),
              [](const auto& left, const auto& right) {
                  return left.first > right.first;
              });
    if (peaks.empty()) {
        return {0.0, 90.0};
    }

    std::vector<std::pair<double, double>> clusters;
    for (const auto& [score, angle] : peaks) {
        bool merged = false;
        for (auto& cluster : clusters) {
            if (AngularDistance(angle, cluster.second) <= 4.0) {
                if (score > cluster.first) {
                    cluster = {score, angle};
                }
                merged = true;
                break;
            }
        }
        if (!merged) {
            clusters.emplace_back(score, angle);
        }
        if (clusters.size() >= 8) {
            break;
        }
    }
    std::sort(clusters.begin(), clusters.end(),
              [](const auto& left, const auto& right) {
                  return left.first > right.first;
              });

    const double primary = clusters.front().second;
    double secondary = std::fmod(primary + 90.0, 180.0);
    for (const auto& cluster : clusters) {
        const double distance = AngularDistance(cluster.second, primary);
        if (distance >= 70.0 && distance <= 110.0) {
            secondary = cluster.second;
            break;
        }
    }
    std::vector<double> directions{primary, secondary};
    if (max_directions >= 4) {
        for (const auto& cluster : clusters) {
            if (AngularDistance(cluster.second, primary) >= 20.0 &&
                AngularDistance(cluster.second, secondary) >= 20.0) {
                directions.push_back(cluster.second);
                directions.push_back(std::fmod(cluster.second + 90.0, 180.0));
                break;
            }
        }
    }
    directions.resize(std::min<size_t>(directions.size(),
                                       static_cast<size_t>(std::max(2, max_directions))));
    return directions;
}

void RemoveSmallComponents(std::vector<uint8_t>* mask, int width, int height,
                           int minimum_pixels) {
    std::vector<int32_t> visited(static_cast<size_t>(width) * height, 0);
    std::vector<int> queue;
    queue.reserve(1024);
    static constexpr int kDx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int kDy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const size_t start = static_cast<size_t>(y) * width + x;
            if ((*mask)[start] == 0 || visited[start] != 0) {
                continue;
            }
            queue.clear();
            queue.push_back(static_cast<int>(start));
            visited[start] = 1;
            for (size_t head = 0; head < queue.size(); ++head) {
                const int index = queue[head];
                const int current_y = index / width;
                const int current_x = index % width;
                for (int direction = 0; direction < 8; ++direction) {
                    const int next_y = current_y + kDy[direction];
                    const int next_x = current_x + kDx[direction];
                    if (next_y < 0 || next_y >= height || next_x < 0 ||
                        next_x >= width) {
                        continue;
                    }
                    const size_t next =
                        static_cast<size_t>(next_y) * width + next_x;
                    if ((*mask)[next] != 0 && visited[next] == 0) {
                        visited[next] = 1;
                        queue.push_back(static_cast<int>(next));
                    }
                }
            }
            if (static_cast<int>(queue.size()) < minimum_pixels) {
                for (const int index : queue) {
                    (*mask)[index] = 0;
                }
            }
        }
    }
}

std::vector<std::pair<int, int>> TraceContour(
    const std::vector<uint8_t>& mask, int width, int height) {
    const int padded_width = width + 2;
    const int padded_height = height + 2;
    std::vector<uint8_t> padded(static_cast<size_t>(padded_width) *
                                    padded_height,
                                0);
    int start_y = -1;
    int start_x = -1;
    for (int y = 0; y < height && start_y < 0; ++y) {
        for (int x = 0; x < width; ++x) {
            if (mask[static_cast<size_t>(y) * width + x] != 0) {
                start_y = y + 1;
                start_x = x + 1;
                break;
            }
        }
    }
    if (start_y < 0) {
        return {};
    }
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            if (mask[static_cast<size_t>(y) * width + x] != 0) {
                padded[static_cast<size_t>(y + 1) * padded_width + x + 1] = 1;
            }
        }
    }

    static constexpr int kDx[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    static constexpr int kDy[8] = {-1, -1, 0, 1, 1, 1, 0, -1};
    const std::pair<int, int> start{start_y, start_x};
    std::pair<int, int> current = start;
    std::pair<int, int> previous{start.first, start.second - 1};
    std::vector<std::pair<int, int>> contour;
    contour.push_back(start);
    const size_t limit = padded.size() * 4 + 32;
    for (size_t step = 0; step < limit; ++step) {
        const int delta_y = previous.first - current.first;
        const int delta_x = previous.second - current.second;
        int direction = 0;
        for (int index = 0; index < 8; ++index) {
            if (kDy[index] == delta_y && kDx[index] == delta_x) {
                direction = index;
                break;
            }
        }
        bool found = false;
        for (int probe = 1; probe <= 8; ++probe) {
            const int index = (direction + probe) % 8;
            const std::pair<int, int> candidate{
                current.first + kDy[index], current.second + kDx[index]};
            if (padded[static_cast<size_t>(candidate.first) * padded_width +
                       candidate.second] != 0) {
                const int back = (direction + probe - 1) % 8;
                previous = {current.first + kDy[back],
                            current.second + kDx[back]};
                current = candidate;
                found = true;
                break;
            }
        }
        if (!found) {
            break;
        }
        if (current == start) {
            break;
        }
        contour.push_back(current);
    }
    for (auto& point : contour) {
        --point.first;
        --point.second;
    }
    return contour;
}

struct Component {
    int old_label = 0;
    int area_pixels = 0;
    Room room;
};

bool BuildRooms(const std::vector<uint8_t>& free,
                const std::vector<uint8_t>& unknown,
                const std::vector<uint8_t>& structural, int width, int height,
                double resolution, double origin_x, double origin_y,
                const Options& options, std::vector<Room>* rooms,
                std::vector<int32_t>* room_ids, std::string* error) {
    const size_t count = static_cast<size_t>(width) * height;
    const int minimum_room_pixels = std::max(
        1, static_cast<int>(std::lround(options.min_room_area_m2 /
                                        std::max(resolution * resolution, 1e-12))));
    std::vector<uint8_t> barrier(count, 0);
    for (size_t index = 0; index < count; ++index) {
        barrier[index] = (structural[index] != 0 || unknown[index] != 0) ? 1 : 0;
    }

    // Distance to the nearest wall/unknown cell (Chebyshev BFS).
    std::vector<int> distance(count, -1);
    std::queue<int> distance_queue;
    for (size_t index = 0; index < count; ++index) {
        if (barrier[index] != 0) {
            distance[index] = 0;
            distance_queue.push(static_cast<int>(index));
        }
    }
    static constexpr int kDx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    static constexpr int kDy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    while (!distance_queue.empty()) {
        const int index = distance_queue.front();
        distance_queue.pop();
        const int x = index % width;
        const int y = index / width;
        for (int direction = 0; direction < 8; ++direction) {
            const int next_x = x + kDx8[direction];
            const int next_y = y + kDy8[direction];
            if (next_x < 0 || next_x >= width || next_y < 0 ||
                next_y >= height) {
                continue;
            }
            const size_t next = static_cast<size_t>(next_y) * width + next_x;
            if (distance[next] < 0) {
                distance[next] = distance[static_cast<size_t>(index)] + 1;
                distance_queue.push(static_cast<int>(next));
            }
        }
    }

    const int min_seed_cells = std::max(
        1, static_cast<int>(std::lround(options.min_seed_distance_m /
                                        std::max(resolution, 1e-6))));
    std::vector<int> candidates;
    candidates.reserve(count / 32);
    for (size_t index = 0; index < count; ++index) {
        if (free[index] != 0 && distance[index] >= min_seed_cells) {
            candidates.push_back(static_cast<int>(index));
        }
    }
    std::sort(candidates.begin(), candidates.end(),
              [&distance](int left, int right) {
                  return distance[left] > distance[right];
              });
    const int spacing_cells = std::max(
        1, static_cast<int>(std::lround(options.seed_spacing_m /
                                        std::max(resolution, 1e-6))));
    const int spacing_squared = spacing_cells * spacing_cells;
    std::vector<int> seeds;
    seeds.reserve(candidates.size() / 16 + 1);
    for (const int index : candidates) {
        const int x = index % width;
        const int y = index / width;
        bool conflict = false;
        for (const int seed : seeds) {
            const int dx = x - seed % width;
            const int dy = y - seed / width;
            if (dx * dx + dy * dy < spacing_squared) {
                conflict = true;
                break;
            }
        }
        if (!conflict) {
            seeds.push_back(index);
        }
    }
    if (seeds.empty()) {
        int best = -1;
        int best_distance = -1;
        for (size_t index = 0; index < count; ++index) {
            if (free[index] != 0 && distance[index] > best_distance) {
                best_distance = distance[index];
                best = static_cast<int>(index);
            }
        }
        if (best >= 0) {
            seeds.push_back(best);
        }
    }
    if (seeds.empty()) {
        room_ids->assign(count, 0);
        rooms->clear();
        return true;
    }

    // Priority-flood watershed: seeds grow from room centres, fronts meet at
    // narrow necks (doors/corridors). Wide necks are merged afterwards.
    int maximum_distance = 0;
    for (const int value : distance) {
        maximum_distance = std::max(maximum_distance, value);
    }
    std::vector<std::vector<int>> buckets(
        static_cast<size_t>(maximum_distance) + 1);
    std::vector<int32_t> labels(count, 0);
    for (size_t seed = 0; seed < seeds.size(); ++seed) {
        labels[static_cast<size_t>(seeds[seed])] =
            static_cast<int32_t>(seed) + 1;
        buckets[static_cast<size_t>(
                    distance[static_cast<size_t>(seeds[seed])])]
            .push_back(seeds[seed]);
    }
    std::unordered_map<uint64_t, int> necks;
    static constexpr int kDx4[4] = {1, -1, 0, 0};
    static constexpr int kDy4[4] = {0, 0, 1, -1};
    for (int level = maximum_distance; level >= 0; --level) {
        for (size_t head = 0; head < buckets[static_cast<size_t>(level)].size();
             ++head) {
            const int index = buckets[static_cast<size_t>(level)][head];
            const int32_t label = labels[static_cast<size_t>(index)];
            if (label == 0) {
                continue;
            }
            const int x = index % width;
            const int y = index / width;
            for (int direction = 0; direction < 4; ++direction) {
                const int next_x = x + kDx4[direction];
                const int next_y = y + kDy4[direction];
                if (next_x < 0 || next_x >= width || next_y < 0 ||
                    next_y >= height) {
                    continue;
                }
                const size_t next =
                    static_cast<size_t>(next_y) * width + next_x;
                if (free[next] == 0) {
                    continue;
                }
                if (labels[next] == 0) {
                    labels[next] = label;
                    buckets[static_cast<size_t>(distance[next])].push_back(
                        static_cast<int>(next));
                } else if (labels[next] != label) {
                    const int half_width =
                        std::min(distance[static_cast<size_t>(index)],
                                 distance[next]);
                    uint64_t left = static_cast<uint64_t>(label);
                    uint64_t right = static_cast<uint64_t>(labels[next]);
                    if (left > right) {
                        std::swap(left, right);
                    }
                    const uint64_t key = (left << 32) | right;
                    auto [iterator, inserted] =
                        necks.emplace(key, half_width);
                    if (!inserted) {
                        iterator->second =
                            std::max(iterator->second, half_width);
                    }
                }
            }
        }
    }

    // Fill free pockets that were not reached by a seed.
    std::queue<int> fill_queue;
    for (size_t index = 0; index < count; ++index) {
        if (labels[index] > 0) {
            fill_queue.push(static_cast<int>(index));
        }
    }
    while (!fill_queue.empty()) {
        const int index = fill_queue.front();
        fill_queue.pop();
        const int x = index % width;
        const int y = index / width;
        for (int direction = 0; direction < 4; ++direction) {
            const int next_x = x + kDx4[direction];
            const int next_y = y + kDy4[direction];
            if (next_x < 0 || next_x >= width || next_y < 0 ||
                next_y >= height) {
                continue;
            }
            const size_t next =
                static_cast<size_t>(next_y) * width + next_x;
            if (free[next] != 0 && labels[next] == 0) {
                labels[next] = labels[static_cast<size_t>(index)];
                fill_queue.push(static_cast<int>(next));
            }
        }
    }

    class DisjointSet {
    public:
        explicit DisjointSet(size_t size) : parent_(size), rank_(size, 0) {
            for (size_t index = 0; index < size; ++index) {
                parent_[index] = static_cast<int>(index);
            }
        }
        int Find(int index) {
            while (parent_[static_cast<size_t>(index)] != index) {
                parent_[static_cast<size_t>(index)] =
                    parent_[static_cast<size_t>(
                        parent_[static_cast<size_t>(index)])];
                index = parent_[static_cast<size_t>(index)];
            }
            return index;
        }
        void Unite(int left, int right) {
            int root_left = Find(left);
            int root_right = Find(right);
            if (root_left == root_right) {
                return;
            }
            if (rank_[static_cast<size_t>(root_left)] <
                rank_[static_cast<size_t>(root_right)]) {
                std::swap(root_left, root_right);
            }
            parent_[static_cast<size_t>(root_right)] = root_left;
            if (rank_[static_cast<size_t>(root_left)] ==
                rank_[static_cast<size_t>(root_right)]) {
                ++rank_[static_cast<size_t>(root_left)];
            }
        }

    private:
        std::vector<int> parent_;
        std::vector<int> rank_;
    };
    DisjointSet disjoint_set(seeds.size());
    const int merge_cells = std::max(
        0, static_cast<int>(std::lround(options.merge_width_m /
                                        std::max(resolution, 1e-6))));
    for (const auto& [key, half_width] : necks) {
        if (2 * half_width >= merge_cells) {
            const int left = static_cast<int>(key >> 32) - 1;
            const int right = static_cast<int>(key & 0xffffffffULL) - 1;
            if (left >= 0 && right >= 0) {
                disjoint_set.Unite(left, right);
            }
        }
    }

    std::vector<int> root_area(seeds.size(), 0);
    for (size_t index = 0; index < count; ++index) {
        if (labels[index] > 0) {
            ++root_area[static_cast<size_t>(
                disjoint_set.Find(labels[index] - 1))];
        }
    }
    std::vector<int> root_new(seeds.size(), 0);
    int kept = 0;
    for (size_t root = 0; root < seeds.size(); ++root) {
        if (root_area[root] >= minimum_room_pixels) {
            root_new[root] = ++kept;
        }
    }
    if (kept == 0) {
        room_ids->assign(count, 0);
        rooms->clear();
        return true;
    }
    for (size_t index = 0; index < count; ++index) {
        if (labels[index] > 0) {
            const int root = disjoint_set.Find(labels[index] - 1);
            labels[index] = root_new[static_cast<size_t>(root)];
        }
    }

    struct Accumulator {
        int min_x = std::numeric_limits<int>::max();
        int max_x = -1;
        int min_y = std::numeric_limits<int>::max();
        int max_y = -1;
        int pixels = 0;
    };
    std::vector<Accumulator> accumulators(static_cast<size_t>(kept) + 1);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            const int32_t label = labels[static_cast<size_t>(y) * width + x];
            if (label <= 0) {
                continue;
            }
            auto& accumulator = accumulators[static_cast<size_t>(label)];
            accumulator.min_x = std::min(accumulator.min_x, x);
            accumulator.max_x = std::max(accumulator.max_x, x);
            accumulator.min_y = std::min(accumulator.min_y, y);
            accumulator.max_y = std::max(accumulator.max_y, y);
            ++accumulator.pixels;
        }
    }

    std::vector<Component> components;
    components.reserve(static_cast<size_t>(kept));
    for (int label = 1; label <= kept; ++label) {
        const auto& accumulator = accumulators[static_cast<size_t>(label)];
        if (accumulator.pixels <= 0) {
            continue;
        }
        const int local_width = accumulator.max_x - accumulator.min_x + 1;
        const int local_height = accumulator.max_y - accumulator.min_y + 1;
        std::vector<uint8_t> local_mask(
            static_cast<size_t>(local_width) * local_height, 0);
        for (int y = accumulator.min_y; y <= accumulator.max_y; ++y) {
            for (int x = accumulator.min_x; x <= accumulator.max_x; ++x) {
                if (labels[static_cast<size_t>(y) * width + x] == label) {
                    local_mask[static_cast<size_t>(y - accumulator.min_y) *
                                   local_width +
                               (x - accumulator.min_x)] = 1;
                }
            }
        }
        auto contour_pixels =
            TraceContour(local_mask, local_width, local_height);
        if (contour_pixels.size() < 4) {
            continue;
        }
        std::vector<Point2d> pixel_points;
        pixel_points.reserve(contour_pixels.size());
        for (const auto& [y, x] : contour_pixels) {
            pixel_points.push_back(
                {static_cast<double>(x + accumulator.min_x),
                 static_cast<double>(y + accumulator.min_y)});
        }
        const auto simplified = SimplifyClosed(pixel_points, 1.5);
        if (simplified.size() < 3) {
            continue;
        }
        Component component;
        component.old_label = label;
        component.area_pixels = accumulator.pixels;
        component.room.contour.reserve(simplified.size());
        double sum_x = 0.0;
        double sum_y = 0.0;
        for (const auto& point : simplified) {
            const double world_x =
                origin_x + (point.x + 0.5) * resolution;
            const double world_y =
                origin_y + (height - point.y - 0.5) * resolution;
            component.room.contour.push_back({world_x, world_y});
            sum_x += world_x;
            sum_y += world_y;
        }
        const double area =
            PolygonArea(component.room.contour);
        if (area < options.min_room_area_m2) {
            continue;
        }
        component.room.area_m2 = area;
        const double mean_x =
            sum_x / static_cast<double>(component.room.contour.size());
        const double mean_y =
            sum_y / static_cast<double>(component.room.contour.size());
        double covariance_xx = 0.0;
        double covariance_yy = 0.0;
        double covariance_xy = 0.0;
        for (const auto& point : component.room.contour) {
            const double dx = point.x - mean_x;
            const double dy = point.y - mean_y;
            covariance_xx += dx * dx;
            covariance_yy += dy * dy;
            covariance_xy += dx * dy;
        }
        const double inverse =
            1.0 / static_cast<double>(component.room.contour.size());
        covariance_xx *= inverse;
        covariance_yy *= inverse;
        covariance_xy *= inverse;
        const double yaw =
            0.5 * std::atan2(2.0 * covariance_xy,
                             covariance_xx - covariance_yy);
        const double ux = std::cos(yaw);
        const double uy = std::sin(yaw);
        const double vx = -uy;
        const double vy = ux;
        double min_u = std::numeric_limits<double>::max();
        double max_u = std::numeric_limits<double>::lowest();
        double min_v = std::numeric_limits<double>::max();
        double max_v = std::numeric_limits<double>::lowest();
        for (const auto& point : component.room.contour) {
            const double dx = point.x - mean_x;
            const double dy = point.y - mean_y;
            const double u = dx * ux + dy * uy;
            const double v = dx * vx + dy * vy;
            min_u = std::min(min_u, u);
            max_u = std::max(max_u, u);
            min_v = std::min(min_v, v);
            max_v = std::max(max_v, v);
        }
        double width_m = max_u - min_u;
        double height_m = max_v - min_v;
        double final_yaw = yaw;
        if (height_m > width_m) {
            std::swap(width_m, height_m);
            final_yaw += kPi / 2.0;
        }
        while (final_yaw > kPi / 2.0) final_yaw -= kPi;
        while (final_yaw < -kPi / 2.0) final_yaw += kPi;
        component.room.width_m = width_m;
        component.room.height_m = height_m;
        component.room.yaw_rad = final_yaw;
        component.room.center.x =
            mean_x + ux * ((max_u + min_u) * 0.5) +
            vx * ((max_v + min_v) * 0.5);
        component.room.center.y =
            mean_y + uy * ((max_u + min_u) * 0.5) +
            vy * ((max_v + min_v) * 0.5);
        components.push_back(std::move(component));
    }

    std::sort(components.begin(), components.end(),
              [](const Component& left, const Component& right) {
                  return left.room.area_m2 > right.room.area_m2;
              });
    rooms->clear();
    rooms->reserve(components.size());
    std::vector<int32_t> new_ids(static_cast<size_t>(kept) + 1, 0);
    for (size_t index = 0; index < components.size(); ++index) {
        Component& component = components[index];
        component.room.id = static_cast<int>(index) + 1;
        new_ids[static_cast<size_t>(component.old_label)] =
            component.room.id;
        rooms->push_back(std::move(component.room));
    }
    room_ids->assign(count, 0);
    for (size_t index = 0; index < count; ++index) {
        if (labels[index] > 0) {
            (*room_ids)[index] =
                new_ids[static_cast<size_t>(labels[index])];
        }
    }
    if (rooms->empty() && error != nullptr) {
        error->clear();
    }
    return true;
}

}  // namespace

bool Process(int width, int height, double resolution, double origin_x,
             double origin_y, const std::vector<int32_t>& grid,
             const Options& options, Result* result, std::string* error) {
    if (result == nullptr) {
        if (error != nullptr) *error = "result must not be null";
        return false;
    }
    if (width <= 0 || height <= 0 ||
        grid.size() != static_cast<size_t>(width) * height) {
        if (error != nullptr) *error = "invalid grid dimensions or data size";
        return false;
    }
    if (!std::isfinite(resolution) || resolution <= 0.0) {
        if (error != nullptr) *error = "resolution must be positive";
        return false;
    }
    if (options.min_room_area_m2 <= 0.0 || options.merge_width_m < 0.0 ||
        options.seed_spacing_m <= 0.0 ||
        options.min_seed_distance_m <= 0.0 ||
        options.wall_length_m <= 0.0) {
        if (error != nullptr) *error = "invalid room_segmentation options";
        return false;
    }

    const size_t count = static_cast<size_t>(width) * height;
    std::vector<uint8_t> occupied(count, 0);
    std::vector<uint8_t> free(count, 0);
    std::vector<uint8_t> unknown(count, 0);
    int occupied_before = 0;
    for (size_t index = 0; index < count; ++index) {
        const int value = grid[index];
        if (value < 0) {
            unknown[index] = 1;
        } else if (value >= options.occupied_value) {
            occupied[index] = 1;
            ++occupied_before;
        } else if (value <= options.free_value) {
            free[index] = 1;
        } else {
            unknown[index] = 1;
        }
    }

    std::vector<int> occupied_indices;
    occupied_indices.reserve(occupied_before);
    for (size_t index = 0; index < count; ++index) {
        if (occupied[index] != 0) {
            occupied_indices.push_back(static_cast<int>(index));
        }
    }
    const auto directions =
        DominantDirections(occupied_indices, width, options.max_directions);

    const int length = std::max(
        7, std::min(81, static_cast<int>(std::lround(
                            options.wall_length_m / resolution)) |
                           1));
    std::vector<uint8_t> structural(count, 0);
    for (const double angle : directions) {
        const auto offsets = LineOffsets(angle, length);
        if (offsets.empty()) {
            continue;
        }
        std::vector<int16_t> support(count, 0);
        for (const auto& [dy, dx] : offsets) {
            const int start_y = std::max(0, -dy);
            const int end_y = std::min(height, height - dy);
            const int start_x = std::max(0, -dx);
            const int end_x = std::min(width, width - dx);
            for (int y = start_y; y < end_y; ++y) {
                const size_t target_row = static_cast<size_t>(y) * width;
                const size_t source_row =
                    static_cast<size_t>(y + dy) * width;
                for (int x = start_x; x < end_x; ++x) {
                    if (occupied[source_row + x + dx] != 0) {
                        ++support[target_row + x];
                    }
                }
            }
        }
        const int threshold =
            std::max(2, static_cast<int>(std::lround(0.5 * offsets.size())));
        for (size_t index = 0; index < count; ++index) {
            if (occupied[index] != 0 && support[index] >= threshold) {
                structural[index] = 1;
            }
        }
    }
    if (std::none_of(structural.begin(), structural.end(),
                     [](uint8_t value) { return value != 0; })) {
        structural = occupied;
    }
    const int minimum_wall_pixels =
        std::max(16, static_cast<int>(std::lround(
                         options.min_wall_area_m2 /
                         std::max(resolution * resolution, 1e-12))));
    RemoveSmallComponents(&structural, width, height, minimum_wall_pixels);

    std::vector<int8_t> clean(count, -1);
    int occupied_after = 0;
    for (size_t index = 0; index < count; ++index) {
        if (structural[index] != 0) {
            clean[index] = 100;
            ++occupied_after;
        } else if (occupied[index] != 0 || free[index] != 0) {
            clean[index] = 0;
        } else {
            clean[index] = -1;
        }
    }

    result->width = width;
    result->height = height;
    result->resolution = resolution;
    result->origin_x = origin_x;
    result->origin_y = origin_y;
    result->directions_deg = directions;
    result->occupied_before = occupied_before;
    result->occupied_after = occupied_after;
    result->clean = std::move(clean);
    if (!BuildRooms(free, unknown, structural, width, height, resolution,
                    origin_x, origin_y, options, &result->rooms,
                    &result->room_id, error)) {
        return false;
    }
    return true;
}

}  // namespace room_segmentation
}  // namespace perception
}  // namespace autonomy
