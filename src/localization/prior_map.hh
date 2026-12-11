#pragma once

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace rmcs {

// 先验地图：支持单个 .pcd 文件，或由离线工具生成的先验地图包目录（含 map.pcd 与可选 scan_context.bin）
class PriorMap {
public:
    using Point = pcl::PointXYZ;
    using PointCloud = pcl::PointCloud<Point>;

    explicit PriorMap(const std::string& path) {
        const std::filesystem::path input{path};
        std::filesystem::path pcd_path = input;
        if (std::filesystem::is_directory(input)) {
            bundle_dir_ = input;
            pcd_path = input / "map.pcd";
        }
        if (pcl::io::loadPCDFile(pcd_path.string(), *map) == -1 || map->empty()) {
            throw std::runtime_error("failed to load map pcd file: " + pcd_path.string());
        }
        kdtree.setInputCloud(map);
    }

    auto cloud() const -> const PointCloud& { return *map; }

    auto bundle_dir() const -> const std::optional<std::filesystem::path>& { return bundle_dir_; }

    auto crop(const Eigen::Vector3f& center, double radius) const -> std::shared_ptr<PointCloud> {
        auto indices = pcl::Indices{};
        auto distances = std::vector<float>{};
        kdtree.radiusSearch(Point{center.x(), center.y(), center.z()}, radius, indices, distances);

        auto result = std::make_shared<PointCloud>();
        result->reserve(indices.size());
        for (const auto index : indices) {
            result->push_back(map->at(static_cast<std::size_t>(index)));
        }
        return result;
    }

private:
    std::optional<std::filesystem::path> bundle_dir_;
    std::shared_ptr<PointCloud> map = std::make_shared<PointCloud>();
    pcl::KdTreeFLANN<Point> kdtree;
};

} // namespace rmcs
