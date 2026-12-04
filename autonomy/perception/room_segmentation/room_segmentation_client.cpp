// Copyright 2026 The Openbot Authors.
//
// Demo client for the room_segmentation AutoLink service. It loads a map_server PGM/YAML,
// calls OccupancyGrid -> GridMap, and writes clean/room PGM plus a PPM overlay.
// This binary is only a test/visualisation helper; the service is the product.

#include <CLI/CLI.hpp>

#include <autolink/autolink.hpp>
#include <automsgs/msgs/map_msgs/grid_map.pb.h>
#include <automsgs/msgs/map_msgs/occupancy_grid.pb.h>

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace map_msgs = automsgs::msgs::map_msgs;

struct MapImage {
    int width = 0;
    int height = 0;
    double resolution = 0.05;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::string frame_id = "map";
    std::vector<uint8_t> pixels;
};

bool ReadToken(std::istream& stream, std::string* token) {
    *token = "";
    char character = '\0';
    while (stream.get(character)) {
        if (character == '#') {
            stream.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            continue;
        }
        if (std::isspace(static_cast<unsigned char>(character))) {
            continue;
        }
        *token = std::string(1, character);
        break;
    }
    if (token->empty()) {
        return false;
    }
    while (stream.get(character)) {
        if (std::isspace(static_cast<unsigned char>(character))) {
            break;
        }
        token->push_back(character);
    }
    return true;
}

bool ReadPgm(const std::string& path, int* width, int* height,
             std::vector<uint8_t>* pixels, std::string* error) {
    std::ifstream stream(path, std::ios::binary);
    if (!stream) {
        *error = "cannot open " + path;
        return false;
    }
    std::string magic;
    std::string token;
    if (!ReadToken(stream, &magic) || (magic != "P5" && magic != "P2")) {
        *error = "only P5/P2 PGM is supported";
        return false;
    }
    if (!ReadToken(stream, &token)) {
        *error = "missing PGM width";
        return false;
    }
    *width = std::stoi(token);
    if (!ReadToken(stream, &token)) {
        *error = "missing PGM height";
        return false;
    }
    *height = std::stoi(token);
    if (!ReadToken(stream, &token)) {
        *error = "missing PGM max value";
        return false;
    }
    const int maximum = std::stoi(token);
    if (*width <= 0 || *height <= 0 || maximum <= 0 || maximum > 255) {
        *error = "invalid PGM header";
        return false;
    }
    pixels->assign(static_cast<size_t>(*width) * *height, 0);
    if (magic == "P5") {
        stream.read(reinterpret_cast<char*>(pixels->data()),
                    static_cast<std::streamsize>(pixels->size()));
        if (!stream) {
            *error = "truncated PGM payload";
            return false;
        }
    } else {
        for (auto& value : *pixels) {
            if (!ReadToken(stream, &token)) {
                *error = "truncated P2 payload";
                return false;
            }
            value = static_cast<uint8_t>(std::stoi(token));
        }
    }
    return true;
}

bool ReadMapYaml(const std::string& path, MapImage* image, std::string* error) {
    std::ifstream stream(path);
    if (!stream) {
        *error = "cannot open " + path;
        return false;
    }
    std::string image_name;
    std::string line;
    while (std::getline(stream, line)) {
        const auto comment = line.find('#');
        if (comment != std::string::npos) {
            line = line.substr(0, comment);
        }
        const auto separator = line.find(':');
        if (separator == std::string::npos) {
            continue;
        }
        const std::string key = line.substr(0, separator);
        std::string value = line.substr(separator + 1);
        value.erase(0, value.find_first_not_of(" \t"));
        value.erase(value.find_last_not_of(" \t") + 1);
        if (key == "image") {
            image_name = value;
        } else if (key == "resolution") {
            image->resolution = std::stod(value);
        } else if (key == "origin") {
            const auto begin = value.find('[');
            const auto end = value.find(']');
            if (begin != std::string::npos && end != std::string::npos) {
                std::stringstream values(value.substr(begin + 1, end - begin - 1));
                std::string item;
                std::vector<double> numbers;
                while (std::getline(values, item, ',')) {
                    numbers.push_back(std::stod(item));
                }
                if (numbers.size() >= 2) {
                    image->origin_x = numbers[0];
                    image->origin_y = numbers[1];
                }
            }
        } else if (key == "frame_id") {
            image->frame_id = value;
        }
    }
    if (image_name.empty()) {
        *error = "yaml has no image";
        return false;
    }
    if (image_name.front() != '/') {
        const auto slash = path.find_last_of('/');
        image_name = (slash == std::string::npos ? std::string() : path.substr(0, slash + 1)) +
                     image_name;
    }
    return ReadPgm(image_name, &image->width, &image->height, &image->pixels,
                   error);
}

int PgmToOccupancy(uint8_t value) {
    if (value < 90) {
        return 100;
    }
    if (value >= 240) {
        return 0;
    }
    return -1;
}

bool WritePgm(const std::string& path, const std::vector<uint8_t>& pixels,
              int width, int height, std::string* error) {
    std::ofstream stream(path, std::ios::binary);
    if (!stream) {
        *error = "cannot write " + path;
        return false;
    }
    stream << "P5\n" << width << " " << height << "\n255\n";
    stream.write(reinterpret_cast<const char*>(pixels.data()),
                 static_cast<std::streamsize>(pixels.size()));
    return static_cast<bool>(stream);
}

void PaletteColor(int index, uint8_t* red, uint8_t* green, uint8_t* blue) {
    static constexpr uint8_t kColors[12][3] = {
        {233, 96, 96},   {76, 141, 220},  {86, 181, 112},
        {233, 170, 65},  {159, 112, 214}, {65, 186, 190},
        {222, 112, 176}, {140, 158, 72},  {120, 132, 224},
        {215, 134, 82},  {94, 168, 146},  {196, 120, 140}};
    const auto& color = kColors[std::max(0, index) % 12];
    *red = color[0];
    *green = color[1];
    *blue = color[2];
}

}  // namespace

int main(int argc, char** argv) {
    CLI::App app{"Room segmentation AutoLink service demo client"};
    std::string map_path;
    std::string service_name = "/perception/room_segmentation/process_map";
    std::string output_directory = "/tmp/room_segmentation";
    app.add_option("--map", map_path, "map_server PGM/YAML")->required();
    app.add_option("--service", service_name, "AutoLink service name");
    app.add_option("--out-dir", output_directory, "output directory");
    CLI11_PARSE(app, argc, argv);

    MapImage image;
    std::string error;
    if (!ReadMapYaml(map_path, &image, &error)) {
        std::cerr << error << std::endl;
        return 1;
    }
    if (!autolink::Init(argv[0])) {
        std::cerr << "autolink::Init failed" << std::endl;
        return 1;
    }
    auto node = autolink::CreateNode("perception_room_segmentation_client");
    if (node == nullptr) {
        std::cerr << "failed to create node" << std::endl;
        return 1;
    }
    auto client =
        node->CreateClient<map_msgs::OccupancyGrid, map_msgs::GridMap>(
            service_name);
    if (client == nullptr) {
        std::cerr << "failed to create client" << std::endl;
        return 1;
    }

    auto request = std::make_shared<map_msgs::OccupancyGrid>();
    request->mutable_header()->set_frame_id(image.frame_id);
    auto* info = request->mutable_info();
    info->set_resolution(static_cast<float>(image.resolution));
    info->set_width(static_cast<uint32_t>(image.width));
    info->set_height(static_cast<uint32_t>(image.height));
    auto* origin = info->mutable_origin();
    origin->mutable_position()->set_x(image.origin_x);
    origin->mutable_position()->set_y(image.origin_y);
    origin->mutable_orientation()->set_w(1.0);
    request->mutable_data()->Reserve(image.width * image.height);
    for (const uint8_t value : image.pixels) {
        request->add_data(PgmToOccupancy(value));
    }

    std::shared_ptr<map_msgs::GridMap> response;
    const auto request_started = std::chrono::steady_clock::now();
    for (int attempt = 0; attempt < 50 && response == nullptr; ++attempt) {
        response = client->SendRequest(request);
        if (response == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    if (response == nullptr) {
        std::cerr << "service " << service_name << " is not available"
                  << std::endl;
        return 1;
    }
    const double roundtrip_ms =
        std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - request_started)
            .count();
    if (response->layers_size() < 2 || response->data_size() < 2) {
        std::cerr << "response does not contain clean_occupancy/room_id"
                  << std::endl;
        return 1;
    }

    std::vector<uint8_t> clean_pixels(static_cast<size_t>(image.width) *
                                      image.height);
    std::vector<uint8_t> room_pixels(clean_pixels.size(), 205);
    std::vector<uint8_t> room_ids(static_cast<size_t>(image.width) *
                                  image.height, 0);
    const auto& clean_data = response->data(0).data();
    const auto& room_data = response->data(1).data();
    if (clean_data.size() != clean_pixels.size() ||
        room_data.size() != clean_pixels.size()) {
        std::cerr << "response layer size mismatch" << std::endl;
        return 1;
    }
    int occupied_before = 0;
    int occupied_after = 0;
    int maximum_room = 0;
    for (size_t index = 0; index < clean_pixels.size(); ++index) {
        const int value = static_cast<int>(std::lround(clean_data[index]));
        clean_pixels[index] = value < 0 ? 205 : (value == 0 ? 254 : 0);
        const int room = static_cast<int>(std::lround(room_data[index]));
        room_ids[index] = static_cast<uint8_t>(std::clamp(room, 0, 255));
        maximum_room = std::max(maximum_room, room);
        room_pixels[index] =
            room <= 0 ? 205 : static_cast<uint8_t>(std::min(room, 254));
        if (PgmToOccupancy(image.pixels[index]) == 100) ++occupied_before;
        if (value == 100) ++occupied_after;
    }

    int crop_x0 = image.width - 1;
    int crop_y0 = image.height - 1;
    int crop_x1 = 0;
    int crop_y1 = 0;
    for (int y = 0; y < image.height; ++y) {
        for (int x = 0; x < image.width; ++x) {
            if (PgmToOccupancy(image.pixels[static_cast<size_t>(y) * image.width + x]) != -1) {
                crop_x0 = std::min(crop_x0, x);
                crop_y0 = std::min(crop_y0, y);
                crop_x1 = std::max(crop_x1, x);
                crop_y1 = std::max(crop_y1, y);
            }
        }
    }
    const int margin = 12;
    crop_x0 = std::max(0, crop_x0 - margin);
    crop_y0 = std::max(0, crop_y0 - margin);
    crop_x1 = std::min(image.width - 1, crop_x1 + margin);
    crop_y1 = std::min(image.height - 1, crop_y1 + margin);
    const int crop_width = crop_x1 - crop_x0 + 1;
    const int crop_height = crop_y1 - crop_y0 + 1;
    std::vector<uint8_t> overlay(static_cast<size_t>(crop_width) * crop_height *
                                 3);
    for (int y = crop_y0; y <= crop_y1; ++y) {
        for (int x = crop_x0; x <= crop_x1; ++x) {
            const size_t index = static_cast<size_t>(y) * image.width + x;
            uint8_t red = image.pixels[index];
            uint8_t green = red;
            uint8_t blue = red;
            const bool occupied = PgmToOccupancy(image.pixels[index]) == 100;
            const int clean_value = static_cast<int>(std::lround(clean_data[index]));
            if (occupied && clean_value != 100) {
                red = static_cast<uint8_t>(red * 0.45 + 222 * 0.55);
                green = static_cast<uint8_t>(green * 0.45 + 84 * 0.55);
                blue = static_cast<uint8_t>(blue * 0.45 + 84 * 0.55);
            }
            const int room = room_ids[index];
            if (room > 0) {
                uint8_t room_red = 0;
                uint8_t room_green = 0;
                uint8_t room_blue = 0;
                PaletteColor(room - 1, &room_red, &room_green, &room_blue);
                bool boundary = false;
                if (x == 0 || y == 0 || x + 1 == image.width ||
                    y + 1 == image.height) {
                    boundary = true;
                } else {
                    boundary = room_ids[index - 1] != room ||
                               room_ids[index + 1] != room ||
                               room_ids[index - image.width] != room ||
                               room_ids[index + image.width] != room;
                }
                const double alpha = boundary ? 0.95 : 0.30;
                red = static_cast<uint8_t>(red * (1.0 - alpha) + room_red * alpha);
                green = static_cast<uint8_t>(green * (1.0 - alpha) +
                                             room_green * alpha);
                blue = static_cast<uint8_t>(blue * (1.0 - alpha) +
                                            room_blue * alpha);
            }
            if (clean_value == 100) {
                red = 25;
                green = 25;
                blue = 25;
            }
            const size_t output =
                (static_cast<size_t>(y - crop_y0) * crop_width +
                 (x - crop_x0)) *
                3;
            overlay[output] = red;
            overlay[output + 1] = green;
            overlay[output + 2] = blue;
        }
    }

    const std::string clean_path = output_directory + "/clean_map.pgm";
    const std::string rooms_path = output_directory + "/rooms.pgm";
    const std::string overlay_path = output_directory + "/overlay.ppm";
    std::error_code filesystem_error;
    std::filesystem::create_directories(output_directory, filesystem_error);
    if (!WritePgm(clean_path, clean_pixels, image.width, image.height, &error) ||
        !WritePgm(rooms_path, room_pixels, image.width, image.height, &error)) {
        std::cerr << error << std::endl;
        return 1;
    }
    std::ofstream overlay_stream(overlay_path, std::ios::binary);
    if (!overlay_stream) {
        std::cerr << "cannot write " << overlay_path << std::endl;
        return 1;
    }
    overlay_stream << "P6\n" << crop_width << " " << crop_height << "\n255\n";
    overlay_stream.write(reinterpret_cast<const char*>(overlay.data()),
                         static_cast<std::streamsize>(overlay.size()));

    std::cout << "map " << image.width << "x" << image.height
              << " res=" << image.resolution
              << " occupied=" << occupied_before << " -> " << occupied_after
              << " rooms=" << maximum_room
              << " service_ms=" << roundtrip_ms << std::endl;
    std::cout << "wrote " << clean_path << ", " << rooms_path << ", "
              << overlay_path << std::endl;
    return 0;
}
