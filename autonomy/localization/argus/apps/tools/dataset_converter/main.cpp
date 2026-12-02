/*
 * Copyright 2026 The Openbot Authors
 */
/**
 * @file main.cpp
 * @brief Dataset conversion utilities.
 *
 * Usage:
 *   argus_dataset_converter kitti_slice --src <KITTI> --dst <out>
 *       [--frames N] [--start I]
 *   argus_dataset_converter --help
 *
 * Python helpers: scripts/convert_kalibr_camera.py, scripts/prepare_spires_gt.py
 */

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <string>

#include <opencv2/imgcodecs.hpp>

#include "apps/dataset/kitti_reader.hpp"

namespace fs = std::filesystem;

namespace {

bool CopyFile(const fs::path& from, const fs::path& to) {
    std::error_code ec;
    return fs::copy_file(from, to, fs::copy_options::none, ec) && !ec;
}

void PrintHelp() {
    std::cerr
        << "Usage:\n"
        << "  argus_dataset_converter kitti_slice --src <KITTI_seq_or_raw> "
           "--dst <out> [--frames N] [--start I]\n"
        << "\n"
        << "Also see:\n"
        << "  python3 scripts/convert_kalibr_camera.py ...\n"
        << "  python3 scripts/prepare_spires_gt.py <sequence>\n";
}

int RunKittiSlice(int argc, char** argv) {
    std::string src;
    std::string dst = "testdata/kitti_real";
    int frames = 3;
    int start = 0;

    for (int i = 0; i < argc; ++i) {
        const std::string a = argv[i];
        auto need = [&](const char* n) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "missing " << n << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (a == "--src") {
            src = need("--src");
        } else if (a == "--dst") {
            dst = need("--dst");
        } else if (a == "--frames") {
            frames = std::stoi(need("--frames"));
        } else if (a == "--start") {
            start = std::stoi(need("--start"));
        } else if (a == "--help" || a == "-h") {
            PrintHelp();
            return 0;
        }
    }
    if (src.empty()) {
        std::cerr << "need --src <KITTI odometry seq or raw sync dir>\n";
        return 2;
    }

    argus::datasets::KittiDataset ds;
    if (!ds.Open(src)) {
        return 1;
    }
    if (start < 0 || start >= static_cast<int>(ds.size())) {
        std::cerr << "bad --start\n";
        return 1;
    }
    if (frames <= 0 || dst.empty()) {
        std::cerr << "Expected positive --frames and a new --dst directory\n";
        return 2;
    }
    const int n = std::min(frames, static_cast<int>(ds.size()) - start);

    std::error_code error;
    if (!fs::create_directories(dst, error)) {
        std::cerr << "Cannot create new output directory " << dst;
        if (error) std::cerr << ": " << error.message();
        else std::cerr << ": destination already exists";
        std::cerr << '\n';
        return 1;
    }
    if (!fs::create_directory(fs::path(dst) / "velodyne", error) ||
        !fs::create_directory(fs::path(dst) / "image_2", error)) {
        std::cerr << "Cannot create KITTI output subdirectories: " << error.message() << '\n';
        return 1;
    }

    std::ofstream times((fs::path(dst) / "times.txt").string());
    if (!times) return 1;
    for (int i = 0; i < n; ++i) {
        argus::datasets::KittiFrame fr;
        if (!ds.Read(static_cast<std::size_t>(start + i), &fr, true, false)) {
            std::cerr << "Read failed at " << (start + i) << "\n";
            return 1;
        }
        char stem[32];
        std::snprintf(stem, sizeof(stem), "%06d", i);
        times << fr.timestamp << '\n';

        {
            std::ofstream bin(
                (fs::path(dst) / "velodyne" / (std::string(stem) + ".bin"))
                    .string(),
                std::ios::binary);
            for (std::size_t k = 0; k < fr.cloud->size(); ++k) {
                const auto& p = (*fr.cloud)[k];
                const float xyz[4] = {p.x, p.y, p.z, p.intensity};
                bin.write(reinterpret_cast<const char*>(xyz), sizeof(xyz));
            }
            bin.close();
            if (!bin) {
                std::cerr << "Writing KITTI cloud failed at frame " << i << '\n';
                return 1;
            }
        }
        if (!fr.image.empty()) {
            const fs::path img =
                fs::path(dst) / "image_2" / (std::string(stem) + ".png");
            if (!cv::imwrite(img.string(), fr.image)) {
                std::cerr << "imwrite failed " << img << "\n";
                return 1;
            }
        }
    }

    times.close();
    if (!times) return 1;
    if (ds.layout() == argus::datasets::KittiLayout::kOdometry) {
        const auto calibration = fs::path(src) / "calib.txt";
        if (fs::exists(calibration) && !CopyFile(calibration, fs::path(dst) / "calib.txt")) {
            std::cerr << "Copying KITTI calibration failed\n";
            return 1;
        }
    } else {
        const auto& c = ds.calib();
        std::ofstream cal((fs::path(dst) / "calib.txt").string());
        cal << "P2:";
        for (int r = 0; r < 3; ++r) {
            for (int col = 0; col < 4; ++col) {
                cal << ' ' << c.P2(r, col);
            }
        }
        cal << "\nTr:";
        for (int r = 0; r < 3; ++r) {
            for (int col = 0; col < 4; ++col) {
                cal << ' ' << c.Tr(r, col);
            }
        }
        cal << '\n';
        cal.close();
        if (!cal) return 1;
    }

    std::ofstream readme((fs::path(dst) / "README.md").string());
    readme << "# Real KITTI slice\n\n"
           "Copied from `"
        << src << "` frames [" << start << ", " << (start + n) << ").\n"
        << "Source layout: "
        << (ds.layout() == argus::datasets::KittiLayout::kOdometry
                ? "odometry"
                : "raw_sync")
        << "\n\nVerify: `verify_kitti " << dst << "`\n";
    readme.close();
    if (!readme) return 1;

    std::cout << "[kitti_slice] copied " << n << " real frames → " << dst
              << "\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        PrintHelp();
        return 2;
    }
    const std::string cmd = argv[1];
    if (cmd == "--help" || cmd == "-h") {
        PrintHelp();
        return 0;
    }
    if (cmd == "kitti_slice") {
        return RunKittiSlice(argc - 2, argv + 2);
    }
    std::cerr << "unknown command: " << cmd << "\n";
    PrintHelp();
    return 2;
}
