#include "localization/global_relocalizer.hh"
#include "mapping/map_bundle.hh"

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <cmath>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <string>
#include <string_view>

namespace {

struct Options {
    std::string input_pcd;
    std::string out_bundle;
    float grid_resolution{1.0f};
    float map_voxel{0.15f};
    std::optional<float> x_min;
    std::optional<float> x_max;
    std::optional<float> y_min;
    std::optional<float> y_max;
    rmcs::ScanContext::Config sc{
        .rings = 20,
        .sectors = 60,
        .max_radius = 15.0f,
        .min_height = 0.2f,
        .max_height = 3.0f,
        .base_height = 0.04f,
    };
    bool help{false};
};

auto print_usage() -> void {
    std::cout
        << "Usage:\n  build_pcd_map_bundle --input <refined.pcd> --out-bundle <prior_bundle> [options]\n\n"
        << "Generates a prior map bundle directory (map.pcd + scan_context.bin) directly loadable\n"
        << "by rmcs_localization (set map_path to <prior_bundle>).\n"
        << "Options:\n"
        << "  --grid-resolution m    Descriptor grid step (default: 1.0)\n"
        << "  --map-voxel m          Output map.pcd voxel size; 0 keeps input points (default: 0.15)\n"
        << "  --x-min / --x-max m    Optional X bounds for descriptor sampling\n"
        << "  --y-min / --y-max m    Optional Y bounds for descriptor sampling\n"
        << "  --sc-rings n           Scan Context rings (default: 20)\n"
        << "  --sc-sectors n         Scan Context sectors (default: 60)\n"
        << "  --sc-max-radius m      Scan Context max radius (default: 15.0)\n"
        << "  --sc-min-height m      Scan Context min height above ground (default: 0.2)\n"
        << "  --sc-max-height m      Scan Context max height above ground (default: 3.0)\n"
        << "  --sc-base-height m     base_link height above ground (default: 0.04)\n"
        << "  -h, --help             Show this message\n";
}

auto parse_args(int argc, char** argv, Options& opts) -> bool {
    for (int i = 1; i < argc; ++i) {
        const std::string_view arg{argv[i]};
        auto need = [&](int count) { return i + count < argc; };
        if (arg == "-h" || arg == "--help") {
            opts.help = true;
            return true;
        } else if ((arg == "--input" || arg == "--map") && need(1)) {
            opts.input_pcd = argv[++i];
        } else if ((arg == "--out-bundle" || arg == "--out") && need(1)) {
            opts.out_bundle = argv[++i];
        } else if ((arg == "--grid-resolution" || arg == "--bundle-step") && need(1)) {
            opts.grid_resolution = std::stof(argv[++i]);
        } else if (arg == "--map-voxel" && need(1)) {
            opts.map_voxel = std::stof(argv[++i]);
        } else if (arg == "--x-min" && need(1)) {
            opts.x_min = std::stof(argv[++i]);
        } else if (arg == "--x-max" && need(1)) {
            opts.x_max = std::stof(argv[++i]);
        } else if (arg == "--y-min" && need(1)) {
            opts.y_min = std::stof(argv[++i]);
        } else if (arg == "--y-max" && need(1)) {
            opts.y_max = std::stof(argv[++i]);
        } else if (arg == "--sc-rings" && need(1)) {
            opts.sc.rings = std::stoi(argv[++i]);
        } else if (arg == "--sc-sectors" && need(1)) {
            opts.sc.sectors = std::stoi(argv[++i]);
        } else if (arg == "--sc-max-radius" && need(1)) {
            opts.sc.max_radius = std::stof(argv[++i]);
        } else if (arg == "--sc-min-height" && need(1)) {
            opts.sc.min_height = std::stof(argv[++i]);
        } else if (arg == "--sc-max-height" && need(1)) {
            opts.sc.max_height = std::stof(argv[++i]);
        } else if ((arg == "--sc-base-height" || arg == "--sc-lidar-height") && need(1)) {
            opts.sc.base_height = std::stof(argv[++i]);
        } else {
            std::cerr << "Unknown or incomplete option: " << arg << '\n';
            return false;
        }
    }
    return !opts.input_pcd.empty() && !opts.out_bundle.empty();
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
        if (opts.grid_resolution <= 0.0f || opts.map_voxel < 0.0f) {
            throw std::invalid_argument{"grid-resolution must be > 0 and map-voxel >= 0"};
        }

        const std::filesystem::path out_dir{opts.out_bundle};
        if (std::filesystem::exists(out_dir) && !std::filesystem::is_empty(out_dir)) {
            throw std::invalid_argument{"output bundle directory must not exist or must be empty"};
        }

        auto raw = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        if (pcl::io::loadPCDFile<pcl::PointXYZ>(opts.input_pcd, *raw) != 0 || raw->empty()) {
            throw std::runtime_error{"failed to load input PCD: " + opts.input_pcd};
        }

        pcl::PointCloud<pcl::PointXYZ> map_cloud;
        if (opts.map_voxel > 0.0f) {
            pcl::VoxelGrid<pcl::PointXYZ> filter;
            filter.setLeafSize(opts.map_voxel, opts.map_voxel, opts.map_voxel);
            filter.setInputCloud(raw);
            filter.filter(map_cloud);
        } else {
            map_cloud = *raw;
        }

        std::optional<rmcs::GlobalRelocalizer::Bounds2D> bounds;
        if (opts.x_min || opts.x_max || opts.y_min || opts.y_max) {
            bounds = rmcs::GlobalRelocalizer::Bounds2D{
                .x_min = opts.x_min.value_or(-1e9f),
                .x_max = opts.x_max.value_or(1e9f),
                .y_min = opts.y_min.value_or(-1e9f),
                .y_max = opts.y_max.value_or(1e9f),
            };
        }

        const auto entries = rmcs::GlobalRelocalizer::build_entries(
            map_cloud, opts.sc, opts.grid_resolution, bounds);

        std::filesystem::create_directories(out_dir);
        if (pcl::io::savePCDFileBinaryCompressed((out_dir / "map.pcd").string(), map_cloud) != 0) {
            throw std::runtime_error{"failed to write map.pcd"};
        }
        rmcs::save_descriptor_bank(out_dir / "scan_context.bin", opts.sc, entries);

        std::cout << "Built prior map bundle at " << opts.out_bundle << ": " << map_cloud.size()
                  << " map points, " << entries.size() << " Scan Context descriptors\n";
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "build_pcd_map_bundle failed: " << e.what() << '\n';
        return 1;
    }
}
