#pragma once

#include "util/logger.hh"

#include <Eigen/Geometry>
#include <pcl/io/pcd_io.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <memory>
#include <string>

namespace rmcs {

// 先验地图：world 系下的 PCD，支持按半径裁剪局部子图
class PriorMap {
public:
    using Point = pcl::PointXYZ;
    using PointCloud = pcl::PointCloud<Point>;

    explicit PriorMap(const std::string& path) {
        if (pcl::io::loadPCDFile(path, *map) == -1) {
            throw util::runtime_error("failed to load map pcd file");
        }
        kdtree.setInputCloud(map);
    }

    auto cloud() const -> const PointCloud& { return *map; }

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
    std::shared_ptr<PointCloud> map = std::make_shared<PointCloud>();
    pcl::KdTreeFLANN<Point> kdtree;
};

} // namespace rmcs
