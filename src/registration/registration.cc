#include "registration/registration.hh"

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
    double distance_threshold{};

    std::shared_ptr<PointCloud> target = std::make_shared<PointCloud>();
    std::shared_ptr<PointCloud> source = std::make_shared<PointCloud>();
    std::shared_ptr<small_gicp::KdTree<PointCloud>> target_tree;

    pcl::VoxelGrid<Point> voxel_grid_filter;
    pcl::StatisticalOutlierRemoval<Point> outlier_removal_filter;

    auto preprocess(const PointCloud& input) -> std::shared_ptr<PointCloud> {
        if (input.empty()) {
            return std::make_shared<PointCloud>();
        }

        auto downsampled = std::make_shared<PointCloud>();
        voxel_grid_filter.setInputCloud(input.makeShared());
        voxel_grid_filter.filter(*downsampled);
        if (downsampled->empty()) {
            return downsampled;
        }

        auto output = std::make_shared<PointCloud>();
        outlier_removal_filter.setInputCloud(downsampled);
        outlier_removal_filter.filter(*output);
        return output;
    }

    auto align(const Eigen::Isometry3f& guess, int iterations) -> Result {
        if (!target || target->empty() || !source || source->empty() || (icp && !target_tree)) {
            return {
                .transformation = guess,
                .fitness = std::numeric_limits<double>::max(),
                .points = source ? source->size() : 0,
                .inliers = 0,
                .error = std::numeric_limits<double>::max(),
                .hessian = Hessian::Zero(),
            };
        }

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
        // 只统计对应距离内的点，与 ICP 的内点均方距离同语义；默认的 getFitnessScore() 把所有点算进去
        const auto result = gicp->getRegistrationResult();
        const auto fitness = result.num_inliers > 0
                               ? gicp->getFitnessScore(distance_threshold)
                               : std::numeric_limits<double>::max();
        return make_result(result, fitness);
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

auto Registration::initialize(const Config& config) -> void {
    pimpl->distance_threshold = config.distance_threshold;
    pimpl->threads = config.threads;

    if (config.type == "ICP") {
        // point-to-point ICP：不利用平面结构，平行墙/地面对其无退化
        pimpl->icp = std::make_unique<Icp>();
        pimpl->icp->reduction.num_threads = pimpl->threads;
        pimpl->icp->rejector.max_dist_sq = config.distance_threshold * config.distance_threshold;
        pimpl->gicp.reset();
    } else {
        pimpl->gicp = std::make_unique<Gicp>();
        pimpl->gicp->setRegistrationType(config.type);
        pimpl->gicp->setNumThreads(pimpl->threads);
        pimpl->gicp->setCorrespondenceRandomness(20);
        pimpl->gicp->setMaxCorrespondenceDistance(config.distance_threshold);
        pimpl->icp.reset();
    }

    pimpl->voxel_grid_filter.setLeafSize(config.voxel_lx, config.voxel_ly, config.voxel_lz);
    pimpl->outlier_removal_filter.setMeanK(config.outlier_mean_k);
    pimpl->outlier_removal_filter.setStddevMulThresh(config.outlier_stddev_mul_thresh);
}

auto Registration::register_map(const PointCloud& map) -> void {
    pimpl->target = pimpl->preprocess(map);
    if (pimpl->target->empty()) {
        pimpl->target_tree.reset();
        return;
    }
    if (pimpl->icp) {
        pimpl->target_tree = std::make_shared<small_gicp::KdTree<PointCloud>>(
            pimpl->target, small_gicp::KdTreeBuilderOMP(pimpl->threads));
    } else {
        pimpl->gicp->setInputTarget(pimpl->target);
    }
}

auto Registration::register_scan(const PointCloud& scan) -> void {
    pimpl->source = pimpl->preprocess(scan);
    if (pimpl->source->empty()) {
        return;
    }
    if (pimpl->gicp) {
        pimpl->gicp->setInputSource(pimpl->source);
    }
}

auto Registration::match(const Eigen::Isometry3f& guess, int iterations) -> Result {
    return pimpl->align(guess, iterations);
}

} // namespace rmcs
