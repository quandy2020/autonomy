// Copyright 2026 The Openbot Authors.
//
// Occupancy-grid structure extraction for room segmentation.
//
// Geometric pipeline:
//   * projection-Hough dominant wall directions,
//   * oriented matched-line filtering (clean map),
//   * free-space component growing and room contour extraction.
//
// No ROS/ROS2 types are used here; the AutoLink service wrapper in
// room_segmentation_service.cpp converts automsgs OccupancyGrid/GridMap.

#pragma once

#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace autonomy {
namespace perception {
namespace room_segmentation {

struct Options {
    // Minimum structural run used by the oriented matched filter.
    double wall_length_m = 0.25;
    // Components smaller than this are discarded.
    double min_wall_area_m2 = 0.02;
    // Rooms smaller than this are discarded.
    double min_room_area_m2 = 2.0;
    // Regions separated by an opening wider than this are merged again.
    double merge_width_m = 0.75;
    // Minimum distance between two watershed seeds.
    double seed_spacing_m = 2.5;
    // Free-space distance required before a pixel can seed a room.
    double min_seed_distance_m = 0.35;
    // 2 for a Manhattan pair; 4 keeps a second perpendicular pair.
    int max_directions = 2;
    // automsgs OccupancyGrid thresholds (0-100).
    int occupied_value = 65;
    int free_value = 19;
};

struct Point {
    double x = 0.0;
    double y = 0.0;
};

struct Room {
    int id = 0;
    double area_m2 = 0.0;
    Point center;
    double width_m = 0.0;
    double height_m = 0.0;
    double yaw_rad = 0.0;
    std::vector<Point> contour;  // map frame, closed implicitly
};

struct Result {
    int width = 0;
    int height = 0;
    double resolution = 0.0;
    double origin_x = 0.0;
    double origin_y = 0.0;
    // -1 unknown, 0 free, 100 occupied (automsgs OccupancyGrid semantics).
    std::vector<int8_t> clean;
    // 0 = no room, 1..rooms.size() = room id.
    std::vector<int32_t> room_id;
    std::vector<Room> rooms;
    std::vector<double> directions_deg;
    int occupied_before = 0;
    int occupied_after = 0;
};

// Processes one automsgs-compatible occupancy grid.
// `grid` stores -1 (unknown) or 0..100 occupancy, row-major, width*height.
bool Process(int width, int height, double resolution, double origin_x,
             double origin_y, const std::vector<int32_t>& grid,
             const Options& options, Result* result, std::string* error);

}  // namespace room_segmentation
}  // namespace perception
}  // namespace autonomy
