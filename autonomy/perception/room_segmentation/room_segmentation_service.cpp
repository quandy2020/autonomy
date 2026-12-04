// Copyright 2026 The Openbot Authors.
//
// AutoLink service wrapper for occupancy-grid room segmentation.
// Request:  automsgs.msgs.map_msgs.OccupancyGrid
// Response: automsgs.msgs.map_msgs.GridMap
//   layers[0] = "clean_occupancy" (float: -1/0/100)
//   layers[1] = "room_id"         (float: 0 = none, 1..N = room)

#include <CLI/CLI.hpp>

#include <autolink/autolink.hpp>
#include <automsgs/msgs/map_msgs/grid_map.pb.h>
#include <automsgs/msgs/map_msgs/occupancy_grid.pb.h>
#include <automsgs/msgs/std_msgs/float32_multi_array.pb.h>

#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "autonomy/perception/room_segmentation/map_structure.hpp"

namespace {

namespace map_msgs = automsgs::msgs::map_msgs;
namespace room_segmentation = autonomy::perception::room_segmentation;

void SetGridLayout(automsgs::msgs::std_msgs::Float32MultiArray* array,
                   int width, int height) {
    auto* layout = array->mutable_layout();
    layout->set_data_offset(0);
    auto* rows = layout->add_dim();
    rows->set_label("row");
    rows->set_size(static_cast<uint32_t>(height));
    rows->set_stride(static_cast<uint32_t>(width) * height);
    auto* columns = layout->add_dim();
    columns->set_label("column");
    columns->set_size(static_cast<uint32_t>(width));
    columns->set_stride(static_cast<uint32_t>(width));
}

bool FillResponse(const map_msgs::OccupancyGrid& request,
                  const room_segmentation::Result& result, map_msgs::GridMap* response,
                  std::string* error) {
    if (response == nullptr) {
        *error = "response is null";
        return false;
    }
    response->Clear();
    auto* info = response->mutable_info();
    info->mutable_header()->CopyFrom(request.header());
    info->set_resolution(static_cast<float>(result.resolution));
    info->set_length_x(static_cast<float>(result.width * result.resolution));
    info->set_length_y(static_cast<float>(result.height * result.resolution));
    auto* pose = info->mutable_pose();
    pose->mutable_position()->set_x(static_cast<double>(result.origin_x));
    pose->mutable_position()->set_y(static_cast<double>(result.origin_y));
    pose->mutable_position()->set_z(0.0);
    pose->mutable_orientation()->set_w(1.0);

    response->add_layers("clean_occupancy");
    response->add_layers("room_id");
    response->add_basic_layers("clean_occupancy");

    auto* clean = response->add_data();
    SetGridLayout(clean, result.width, result.height);
    clean->mutable_data()->Reserve(static_cast<int>(result.clean.size()));
    for (const int8_t value : result.clean) {
        clean->add_data(static_cast<float>(value));
    }

    auto* rooms = response->add_data();
    SetGridLayout(rooms, result.width, result.height);
    rooms->mutable_data()->Reserve(static_cast<int>(result.room_id.size()));
    for (const int32_t value : result.room_id) {
        rooms->add_data(static_cast<float>(value));
    }
    response->set_outer_start_index(0);
    response->set_inner_start_index(0);
    return true;
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Room segmentation occupancy-grid AutoLink service"};
    std::string service_name = "/perception/room_segmentation/process_map";
    room_segmentation::Options options;
    app.add_option("--service", service_name, "AutoLink service name");
    app.add_option("--wall-length-m", options.wall_length_m,
                   "minimum structural run in metres");
    app.add_option("--min-wall-area-m2", options.min_wall_area_m2,
                   "minimum wall component area");
    app.add_option("--min-room-area-m2", options.min_room_area_m2,
                   "minimum room area");
    app.add_option("--merge-width-m", options.merge_width_m,
                   "merge regions connected by openings wider than this");
    app.add_option("--seed-spacing-m", options.seed_spacing_m,
                   "minimum distance between watershed seeds");
    app.add_option("--min-seed-distance-m", options.min_seed_distance_m,
                   "minimum wall clearance for a room seed");
    app.add_option("--max-directions", options.max_directions,
                   "dominant wall directions (2 or 4)");
    CLI11_PARSE(app, argc, argv);

    if (!autolink::Init(argv[0])) {
        std::cerr << "autolink::Init failed" << std::endl;
        return 1;
    }
    auto node = autolink::CreateNode("perception_room_segmentation_service");
    if (node == nullptr) {
        std::cerr << "failed to create AutoLink node" << std::endl;
        return 1;
    }
    auto service = node->CreateService<map_msgs::OccupancyGrid,
                                       map_msgs::GridMap>(
        service_name,
        [options](const std::shared_ptr<map_msgs::OccupancyGrid>& request,
                  std::shared_ptr<map_msgs::GridMap>& response) {
            const int width = static_cast<int>(request->info().width());
            const int height = static_cast<int>(request->info().height());
            if (width <= 0 || height <= 0 ||
                request->data_size() != width * height) {
                std::cerr << "room_segmentation service: invalid OccupancyGrid" << std::endl;
                response->Clear();
                response->mutable_info()->mutable_header()->CopyFrom(
                    request->header());
                return;
            }
            std::vector<int32_t> grid(request->data().begin(),
                                      request->data().end());
            room_segmentation::Result result;
            std::string error;
            if (!room_segmentation::Process(
                    width, height, request->info().resolution(),
                    request->info().origin().position().x(),
                    request->info().origin().position().y(), grid, options,
                    &result, &error)) {
                std::cerr << "room_segmentation service: " << error << std::endl;
                response->Clear();
                response->mutable_info()->mutable_header()->CopyFrom(
                    request->header());
                return;
            }
            if (!FillResponse(*request, result, response.get(), &error)) {
                std::cerr << "room_segmentation service: " << error << std::endl;
            }
        });
    if (service == nullptr) {
        std::cerr << "failed to create service " << service_name << std::endl;
        return 1;
    }
    std::cout << "room_segmentation service listening on " << service_name
              << " (automsgs OccupancyGrid -> GridMap)" << std::endl;
    autolink::WaitForShutdown();
    return 0;
}
