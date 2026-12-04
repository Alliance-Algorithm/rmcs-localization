#include "registration/registration.hh"

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

namespace {

using namespace rmcs;

auto make_icp_config() -> Registration::Config {
    return {
        .type = "ICP",
        .distance_threshold = 1.0,
        .threads = 2,
        .voxel_lx = 0.1f,
        .voxel_ly = 0.1f,
        .voxel_lz = 0.1f,
        .outlier_mean_k = 5,
        .outlier_stddev_mul_thresh = 2.0,
    };
}

auto make_corner_cloud() -> Registration::PointCloud {
    Registration::PointCloud cloud;
    // 三个互相垂直的平面（地面 + X 墙 + Y 墙），6 自由度全可观
    for (int i = 0; i < 20; ++i) {
        for (int j = 0; j < 20; ++j) {
            const float a = static_cast<float>(i) * 0.25f;
            const float b = static_cast<float>(j) * 0.25f;
            cloud.push_back(pcl::PointXYZ{a, b, 0.0f});
            cloud.push_back(pcl::PointXYZ{0.0f, a, b});
            cloud.push_back(pcl::PointXYZ{a, 0.0f, b});
        }
    }
    return cloud;
}

TEST(RegistrationTest, EmptyCloudsDoNotCrash) {
    Registration reg;
    reg.initialize(make_icp_config());

    const Registration::PointCloud empty;
    reg.register_map(empty);
    reg.register_scan(empty);
    const auto result = reg.match(Eigen::Isometry3f::Identity(), 10);

    EXPECT_EQ(result.inliers, 0u);
    EXPECT_EQ(result.points, 0u);
}

TEST(RegistrationTest, RecoversSmallRigidTransform) {
    Registration reg;
    reg.initialize(make_icp_config());

    const auto map = make_corner_cloud();
    const Eigen::Isometry3f truth =
        Eigen::Translation3f{0.15f, -0.1f, 0.05f}
        * Eigen::AngleAxisf{0.08f, Eigen::Vector3f::UnitZ()};

    Registration::PointCloud scan;
    pcl::transformPointCloud(map, scan, truth.inverse().matrix());

    reg.register_map(map);
    reg.register_scan(scan);
    const auto result = reg.match(Eigen::Isometry3f::Identity(), 50);

    EXPECT_GT(result.inliers, 100u);
    EXPECT_LT(result.fitness, 0.01);
    EXPECT_NEAR((result.transformation.translation() - truth.translation()).norm(), 0.0f, 0.05f);
}

} // namespace
