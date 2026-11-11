#include "registration/registration.hh"
#include "util/parameter.hh"

#include <format>
#include <limits>

#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/voxel_grid.h>
#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/factors/icp_factor.hpp>
#include <small_gicp/pcl/pcl_registration.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>

namespace rmcs {

using Point = pcl::PointXYZ;
using Icp = small_gicp::Registration<small_gicp::ICPFactor, small_gicp::ParallelReductionOMP>;
using Gicp = small_gicp::RegistrationPCL<Point, Point>;

struct Registration::Impl {
    std::unique_ptr<Icp> icp;
    std::unique_ptr<Gicp> gicp;
    int threads{};

    std::shared_ptr<PointCloud> target = std::make_shared<PointCloud>();
    std::shared_ptr<PointCloud> source = std::make_shared<PointCloud>();
    std::shared_ptr<small_gicp::KdTree<PointCloud>> target_tree;

    pcl::VoxelGrid<Point> voxel_grid_filter;
    pcl::StatisticalOutlierRemoval<Point> outlier_removal_filter;

    auto preprocess(const PointCloud& input) -> std::shared_ptr<PointCloud> {
        auto downsampled = std::make_shared<PointCloud>();
        voxel_grid_filter.setInputCloud(input.makeShared());
        voxel_grid_filter.filter(*downsampled);

        auto output = std::make_shared<PointCloud>();
        outlier_removal_filter.setInputCloud(downsampled);
        outlier_removal_filter.filter(*output);
        return output;
    }

    auto align(const Eigen::Isometry3f& guess, int iterations) -> Result {
        if (icp) {
            icp->optimizer.max_iterations = iterations;
            const auto result = icp->align(
                *target, *source, *target_tree, Eigen::Isometry3d{guess.matrix().cast<double>()});
            const auto fitness = result.num_inliers > 0
                                   ? 2.0 * result.error / static_cast<double>(result.num_inliers)
                                   : std::numeric_limits<double>::max();
            return make_result(result, fitness);
        }

        gicp->setMaximumIterations(iterations);
        auto aligned = PointCloud{};
        gicp->align(aligned, guess.matrix());
        return make_result(gicp->getRegistrationResult(), gicp->getFitnessScore());
    }

    auto make_result(const small_gicp::RegistrationResult& result, double fitness) const
        -> Result {
        return {
            .transformation = Eigen::Isometry3f{result.T_target_source.matrix().cast<float>()},
            .fitness = fitness,
            .points = source->size(),
            .inliers = result.num_inliers,
            .error = result.error,
            .hessian = result.H,
        };
    }
};

Registration::Registration()
    : pimpl{std::make_unique<Impl>()} {}

Registration::~Registration() = default;

auto Registration::initialize(rclcpp::Node& node, const std::string& prefix) -> void {
    auto p = util::quick_paramtetr_reader{node};
    auto key = [&](std::string_view name) { return std::format("{}.{}", prefix, name); };

    const auto type = p(key("type"), std::string{});
    const auto distance_threshold = p(key("distance_threshold"), double{});
    pimpl->threads = p(key("threads"), int{});

    if (type == "ICP") {
        // point-to-point ICP：不利用平面结构，平行墙/地面对其无退化
        pimpl->icp = std::make_unique<Icp>();
        pimpl->icp->reduction.num_threads = pimpl->threads;
        pimpl->icp->rejector.max_dist_sq = distance_threshold * distance_threshold;
    } else {
        pimpl->gicp = std::make_unique<Gicp>();
        pimpl->gicp->setRegistrationType(type);
        pimpl->gicp->setNumThreads(pimpl->threads);
        pimpl->gicp->setCorrespondenceRandomness(20);
        pimpl->gicp->setMaxCorrespondenceDistance(distance_threshold);
    }

    pimpl->voxel_grid_filter.setLeafSize(
        p(key("voxel_grid.lx"), float{}), p(key("voxel_grid.ly"), float{}),
        p(key("voxel_grid.lz"), float{}));
    pimpl->outlier_removal_filter.setMeanK(p(key("outlier_removal.mean_k"), int{}));
    pimpl->outlier_removal_filter.setStddevMulThresh(
        p(key("outlier_removal.stddev_mul_thresh"), double{}));
}

auto Registration::register_map(const PointCloud& map) -> void {
    pimpl->target = pimpl->preprocess(map);
    if (pimpl->icp) {
        pimpl->target_tree = std::make_shared<small_gicp::KdTree<PointCloud>>(
            pimpl->target, small_gicp::KdTreeBuilderOMP(pimpl->threads));
    } else {
        pimpl->gicp->setInputTarget(pimpl->target);
    }
}

auto Registration::register_scan(const PointCloud& scan) -> void {
    pimpl->source = pimpl->preprocess(scan);
    if (pimpl->gicp) {
        pimpl->gicp->setInputSource(pimpl->source);
    }
}

auto Registration::match(const Eigen::Isometry3f& guess, int iterations) -> Result {
    return pimpl->align(guess, iterations);
}

} // namespace rmcs
