// Copyright 2026 The Openbot Authors.

#include <autolink/autolink.hpp>
#include <automsgs/msgs/map_msgs/grid_map.pb.h>
#include <automsgs/msgs/map_msgs/occupancy_grid.pb.h>
#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <vector>

#include "autonomy/perception/room_segmentation/map_structure.hpp"

namespace {

namespace map_msgs = automsgs::msgs::map_msgs;
namespace room_segmentation = autonomy::perception::room_segmentation;

std::vector<int32_t> TwoRoomMap(int width, int height) {
    std::vector<int32_t> grid(static_cast<size_t>(width) * height, 0);
    for (int x = 0; x < width; ++x) {
        grid[x] = 100;
        grid[static_cast<size_t>(height - 1) * width + x] = 100;
    }
    for (int y = 0; y < height; ++y) {
        grid[static_cast<size_t>(y) * width] = 100;
        grid[static_cast<size_t>(y) * width + width - 1] = 100;
    }
    for (int y = 0; y < height; ++y) {
        if (y < height / 2 - 5 || y > height / 2 + 5) {
            grid[static_cast<size_t>(y) * width + width / 2] = 100;
        }
    }
    return grid;
}

}  // namespace

TEST(RoomSegmentationMapStructure, ExtractsWallsAndRooms) {
    constexpr int kWidth = 100;
    constexpr int kHeight = 80;
    const auto grid = TwoRoomMap(kWidth, kHeight);
    room_segmentation::Options options;
    room_segmentation::Result result;
    std::string error;
    ASSERT_TRUE(room_segmentation::Process(kWidth, kHeight, 0.05, 0.0, 0.0, grid,
                               options, &result, &error))
        << error;
    EXPECT_EQ(result.clean.size(), grid.size());
    EXPECT_EQ(result.room_id.size(), grid.size());
    EXPECT_GT(result.occupied_before, 0);
    EXPECT_LE(result.occupied_after, result.occupied_before);
    EXPECT_FALSE(result.rooms.empty());
    EXPECT_FALSE(result.directions_deg.empty());
}

TEST(RoomSegmentationMapStructure, AutoLinkServiceRoundTrip) {
    auto node = autolink::CreateNode("perception_room_segmentation_test");
    ASSERT_NE(node, nullptr);
    const std::string service_name = "/perception/room_segmentation/test_process";
    auto server = node->CreateService<map_msgs::OccupancyGrid,
                                      map_msgs::GridMap>(
        service_name,
        [](const std::shared_ptr<map_msgs::OccupancyGrid>& request,
           std::shared_ptr<map_msgs::GridMap>& response) {
            response->mutable_info()->set_resolution(
                request->info().resolution());
            response->add_layers("clean_occupancy");
            response->add_layers("room_id");
        });
    ASSERT_NE(server, nullptr);
    auto client =
        node->CreateClient<map_msgs::OccupancyGrid, map_msgs::GridMap>(
            service_name);
    ASSERT_NE(client, nullptr);

    auto request = std::make_shared<map_msgs::OccupancyGrid>();
    request->mutable_info()->set_resolution(0.05F);
    request->mutable_info()->set_width(20);
    request->mutable_info()->set_height(10);
    request->mutable_data()->Reserve(200);
    for (int index = 0; index < 200; ++index) {
        request->add_data(0);
    }
    const auto response = client->SendRequest(request);
    ASSERT_NE(response, nullptr);
    EXPECT_FLOAT_EQ(response->info().resolution(), 0.05F);
    EXPECT_EQ(response->layers_size(), 2);
}

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    if (!autolink::Init(argv[0])) {
        return 1;
    }
    return RUN_ALL_TESTS();
}
