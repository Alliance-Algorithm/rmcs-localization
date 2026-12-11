#include "mapping/map_bundle.hh"
#include "tools/cleanup_visibility.hh"

#include <cmath>
#include <exception>
#include <filesystem>
#include <iostream>
#include <string>
#include <string_view>

namespace {

struct Options {
    std::string input;
    std::string output;
    rmcs::tools::cleanup::Config cleanup;
    double map_voxel{0.15};
    bool help{false};
};

auto print_usage() -> void {
    std::cout
        << "Usage:\n  clean_map_bundle --in <raw_bundle> --out <clean_bundle> [options]\n\n"
        << "Input must be a keyframe bundle directory (keyframes.txt + clouds/*.pcd).\n"
        << "Options:\n"
        << "  --lidar-origin x y z   LiDAR origin in keyframe cloud frame (default: 0 0 0)\n"
        << "  --voxel-resolution m   Free-space cell size (default: 0.2)\n"
        << "  --raycast-range m      Evidence range (default: 20.0)\n"
        << "  --free-observations n  Free-space confirmation count (default: 3)\n"
        << "  --threads n            OpenMP worker threads (default: 4)\n"
        << "  --map-voxel m          Fused map.pcd voxel size; 0 keeps all points (default: 0.15)\n"
        << "  -h, --help             Show this message\n";
}

auto parse_args(int argc, char** argv, Options& opts) -> bool {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        auto need = [&](int count) { return i + count < argc; };
        if (arg == "-h" || arg == "--help") {
            opts.help = true;
            return true;
        } else if ((arg == "--in" || arg == "--input") && need(1)) {
            opts.input = argv[++i];
        } else if ((arg == "--out" || arg == "--output") && need(1)) {
            opts.output = argv[++i];
        } else if (arg == "--voxel-resolution" && need(1)) {
            opts.cleanup.voxel_resolution = std::stod(argv[++i]);
        } else if (arg == "--raycast-range" && need(1)) {
            opts.cleanup.raycast_range = std::stod(argv[++i]);
        } else if (arg == "--free-observations" && need(1)) {
            opts.cleanup.free_observations = std::stoi(argv[++i]);
        } else if (arg == "--threads" && need(1)) {
            opts.cleanup.threads = std::stoi(argv[++i]);
        } else if (arg == "--map-voxel" && need(1)) {
            opts.map_voxel = std::stod(argv[++i]);
        } else if (arg == "--lidar-origin" && need(3)) {
            opts.cleanup.lidar_origin.x() = std::stod(argv[++i]);
            opts.cleanup.lidar_origin.y() = std::stod(argv[++i]);
            opts.cleanup.lidar_origin.z() = std::stod(argv[++i]);
        } else {
            std::cerr << "Unknown or incomplete option: " << arg << '\n';
            return false;
        }
    }
    return !opts.input.empty() && !opts.output.empty();
}

} // namespace

auto main(int argc, char** argv) -> int {
    try {
        Options opts;
        if (!parse_args(argc, argv, opts)) {
            print_usage();
            return 1;
        }
        if (opts.help) {
            print_usage();
            return 0;
        }
        if (!std::isfinite(opts.map_voxel) || opts.map_voxel < 0.0) {
            throw std::invalid_argument{"--map-voxel must be finite and nonnegative"};
        }

        const std::filesystem::path out_dir{opts.output};
        if (std::filesystem::exists(out_dir) && !std::filesystem::is_empty(out_dir)) {
            throw std::invalid_argument{"output directory must not exist or must be empty"};
        }

        const auto frames = rmcs::load_keyframe_bundle(opts.input);
        const auto result = rmcs::tools::cleanup::clean_frames(
            frames, opts.cleanup, [](const char* phase, std::size_t done, std::size_t total) {
                if (done == 1 || done == total || done % 50 == 0) {
                    std::cout << phase << ' ' << done << '/' << total << '\n';
                }
            });

        rmcs::save_keyframe_bundle(out_dir, result.frames, opts.map_voxel);
        std::cout << "Wrote cleaned bundle to " << opts.output << ": "
                  << result.statistics.removed_points << '/' << result.statistics.input_points
                  << " points removed (" << result.statistics.unclassified_points
                  << " unknown retained) in " << result.statistics.elapsed_seconds << " s\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "clean_map_bundle failed: " << e.what() << '\n';
        return 1;
    }
}
