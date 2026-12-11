#include "mapping/map_bundle.hh"

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <format>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace rmcs {

namespace {

using Point = pcl::PointXYZ;
using PointCloud = pcl::PointCloud<Point>;

constexpr std::uint32_t kDescriptorMagic = 0x524D4353U; // 'RMCS'
constexpr std::uint32_t kDescriptorVersion = 1U;
constexpr std::uint32_t kMaxDescriptorEntries = 2'000'000U;

template <typename T>
auto write_pod(std::ostream& out, const T& value) -> void {
    out.write(reinterpret_cast<const char*>(&value), sizeof(T));
}

template <typename T>
auto read_pod(std::istream& in, T& value) -> bool {
    in.read(reinterpret_cast<char*>(&value), sizeof(T));
    return static_cast<bool>(in);
}

auto cloud_file_path(const std::filesystem::path& directory, int index) -> std::filesystem::path {
    return directory / "clouds" / std::format("{:06d}.pcd", index);
}

auto same_config(const ScanContext::Config& lhs, const ScanContext::Config& rhs) -> bool {
    constexpr float kEps = 1e-4f;
    return lhs.rings == rhs.rings && lhs.sectors == rhs.sectors
        && std::abs(lhs.max_radius - rhs.max_radius) <= kEps
        && std::abs(lhs.min_height - rhs.min_height) <= kEps
        && std::abs(lhs.max_height - rhs.max_height) <= kEps
        && std::abs(lhs.base_height - rhs.base_height) <= kEps;
}

} // namespace

auto save_fused_map_pcd(
    const std::filesystem::path& path, const std::vector<BundleKeyframe>& frames, double voxel)
    -> void {
    auto fused = std::make_shared<PointCloud>();
    for (const auto& frame : frames) {
        if (!frame.cloud || frame.cloud->empty() || !frame.pose.matrix().allFinite()) {
            continue;
        }
        PointCloud world;
        pcl::transformPointCloud(*frame.cloud, world, frame.pose.matrix().cast<float>());
        *fused += world;
    }

    PointCloud output;
    if (voxel > 0.0 && !fused->empty()) {
        pcl::VoxelGrid<Point> filter;
        const auto leaf = static_cast<float>(voxel);
        filter.setLeafSize(leaf, leaf, leaf);
        filter.setInputCloud(fused);
        filter.filter(output);
    } else {
        output = std::move(*fused);
    }

    if (output.empty()) {
        throw std::runtime_error{"cannot write empty fused map.pcd"};
    }
    if (pcl::io::savePCDFileBinaryCompressed(path.string(), output) != 0) {
        throw std::runtime_error{std::format("failed to write {}", path.string())};
    }
}

auto save_keyframe_bundle(
    const std::filesystem::path& directory, const std::vector<BundleKeyframe>& frames,
    double map_voxel) -> void {
    if (frames.empty()) {
        throw std::invalid_argument{"cannot save empty keyframe bundle"};
    }

    std::filesystem::create_directories(directory / "clouds");
    std::ofstream out{directory / "keyframes.txt"};
    if (!out) {
        throw std::runtime_error{
            std::format("cannot open {}", (directory / "keyframes.txt").string())};
    }

    out << "# backend_map 1\n# index timestamp tx ty tz qx qy qz qw\n" << std::setprecision(17);
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        if (!frame.cloud || frame.cloud->empty() || !frame.pose.matrix().allFinite()) {
            throw std::invalid_argument{std::format("invalid keyframe at index {}", i)};
        }
        const int idx = static_cast<int>(i);
        const Eigen::Vector3d t = frame.pose.translation();
        const Eigen::Quaterniond q{frame.pose.linear()};
        out << idx << ' ' << frame.timestamp << ' ' << t.x() << ' ' << t.y() << ' ' << t.z() << ' '
            << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';

        const auto pcd_path = cloud_file_path(directory, idx);
        if (pcl::io::savePCDFileBinaryCompressed(pcd_path.string(), *frame.cloud) != 0) {
            throw std::runtime_error{std::format("failed to write {}", pcd_path.string())};
        }
    }
    out.flush();
    if (!out) {
        throw std::runtime_error{"failed to flush keyframes.txt"};
    }

    if (map_voxel >= 0.0) {
        save_fused_map_pcd(directory / "map.pcd", frames, map_voxel);
    }
}

auto load_keyframe_bundle(const std::filesystem::path& directory) -> std::vector<BundleKeyframe> {
    std::ifstream in{directory / "keyframes.txt"};
    if (!in) {
        throw std::runtime_error{
            std::format("cannot open {}", (directory / "keyframes.txt").string())};
    }

    std::vector<BundleKeyframe> frames;
    std::string line;
    while (std::getline(in, line)) {
        const auto first = line.find_first_not_of(" \t\r");
        if (first == std::string::npos) {
            continue;
        }
        if (line[first] == '#') {
            if (line.compare(first, 13, "# backend_map") == 0) {
                std::istringstream ver{line.substr(first + 13)};
                int v = 0;
                if (!(ver >> v) || v != 1) {
                    throw std::runtime_error{"unsupported keyframe bundle version"};
                }
            }
            continue;
        }

        BundleKeyframe frame;
        double tx = 0.0, ty = 0.0, tz = 0.0;
        double qx = 0.0, qy = 0.0, qz = 0.0, qw = 1.0;
        std::istringstream fields{line};
        if (!(fields >> frame.index >> frame.timestamp >> tx >> ty >> tz >> qx >> qy >> qz >> qw)) {
            throw std::runtime_error{"malformed row in keyframes.txt"};
        }
        Eigen::Quaterniond q{qw, qx, qy, qz};
        if (frame.index < 0 || !std::isfinite(frame.timestamp) || !q.coeffs().allFinite()
            || q.squaredNorm() <= 1e-12) {
            throw std::runtime_error{"invalid keyframe pose in keyframes.txt"};
        }
        q.normalize();
        frame.pose = Eigen::Translation3d{tx, ty, tz} * q;

        const auto pcd_path = cloud_file_path(directory, frame.index);
        frame.cloud = std::make_shared<PointCloud>();
        if (pcl::io::loadPCDFile<Point>(pcd_path.string(), *frame.cloud) != 0
            || frame.cloud->empty()) {
            throw std::runtime_error{
                std::format("failed to load keyframe cloud {}", pcd_path.string())};
        }
        frames.push_back(std::move(frame));
    }

    if (frames.empty()) {
        throw std::runtime_error{"empty keyframe bundle"};
    }
    std::ranges::sort(frames, {}, &BundleKeyframe::index);
    return frames;
}

auto save_descriptor_bank(
    const std::filesystem::path& path, const ScanContext::Config& config,
    const std::vector<DescriptorEntry>& entries) -> void {
    std::ofstream out{path, std::ios::binary | std::ios::trunc};
    if (!out) {
        throw std::runtime_error{std::format("cannot open {} for writing", path.string())};
    }

    write_pod(out, kDescriptorMagic);
    write_pod(out, kDescriptorVersion);
    write_pod(out, static_cast<std::int32_t>(config.rings));
    write_pod(out, static_cast<std::int32_t>(config.sectors));
    write_pod(out, config.max_radius);
    write_pod(out, config.min_height);
    write_pod(out, config.max_height);
    write_pod(out, config.base_height);
    write_pod(out, static_cast<std::uint32_t>(entries.size()));

    for (const auto& entry : entries) {
        if (entry.descriptor.rows() != config.rings || entry.descriptor.cols() != config.sectors) {
            throw std::invalid_argument{"descriptor dimensions do not match config"};
        }
        write_pod(out, entry.origin.x());
        write_pod(out, entry.origin.y());
        write_pod(out, entry.origin.z());
        for (int r = 0; r < config.rings; ++r) {
            for (int c = 0; c < config.sectors; ++c) {
                const float v = entry.descriptor(r, c);
                write_pod(out, v);
            }
        }
    }

    out.flush();
    if (!out) {
        throw std::runtime_error{std::format("failed to flush {}", path.string())};
    }
}

auto load_descriptor_bank(
    const std::filesystem::path& path, const ScanContext::Config& expected_config)
    -> std::optional<std::vector<DescriptorEntry>> {
    std::ifstream in{path, std::ios::binary};
    if (!in) {
        return std::nullopt;
    }

    std::uint32_t magic = 0;
    std::uint32_t version = 0;
    std::int32_t rings = 0;
    std::int32_t sectors = 0;
    ScanContext::Config stored{};
    std::uint32_t count = 0;
    if (!read_pod(in, magic) || !read_pod(in, version) || magic != kDescriptorMagic
        || version != kDescriptorVersion || !read_pod(in, rings) || !read_pod(in, sectors)
        || !read_pod(in, stored.max_radius) || !read_pod(in, stored.min_height)
        || !read_pod(in, stored.max_height) || !read_pod(in, stored.base_height)
        || !read_pod(in, count) || count > kMaxDescriptorEntries) {
        return std::nullopt;
    }
    stored.rings = rings;
    stored.sectors = sectors;
    if (!same_config(stored, expected_config)) {
        return std::nullopt;
    }

    std::vector<DescriptorEntry> entries;
    entries.reserve(count);
    for (std::uint32_t i = 0; i < count; ++i) {
        float ox = 0.0f, oy = 0.0f, oz = 0.0f;
        if (!read_pod(in, ox) || !read_pod(in, oy) || !read_pod(in, oz)
            || !std::isfinite(ox) || !std::isfinite(oy) || !std::isfinite(oz)) {
            return std::nullopt;
        }
        ScanContext::Descriptor desc{rings, sectors};
        for (int r = 0; r < rings; ++r) {
            for (int c = 0; c < sectors; ++c) {
                float v = 0.0f;
                if (!read_pod(in, v) || !std::isfinite(v)) {
                    return std::nullopt;
                }
                desc(r, c) = v;
            }
        }
        entries.push_back({Eigen::Vector3f{ox, oy, oz}, std::move(desc)});
    }
    return entries;
}

} // namespace rmcs
