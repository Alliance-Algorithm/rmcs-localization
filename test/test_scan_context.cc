#include "registration/scan_context.hh"

#include <gtest/gtest.h>
#include <pcl/common/transforms.h>

#include <cmath>
#include <numbers>

namespace {

using namespace rmcs;

auto make_config() -> ScanContext::Config {
    return {
        .rings = 20,
        .sectors = 60,
        .max_radius = 15.0f,
        .min_height = 0.2f,
        .max_height = 3.0f,
        .base_height = 0.01f,
    };
}

auto make_asymmetric_room() -> ScanContext::PointCloud {
    ScanContext::PointCloud cloud;
    // 在不同方位与半径放置不同高度的墙/柱子
    for (int i = 0; i < 60; ++i) {
        const float angle = static_cast<float>(i) / 60.0f * 2.0f * std::numbers::pi_v<float>;
        const float radius = 4.0f + 3.0f * std::sin(angle) + 1.5f * std::cos(2.0f * angle);
        const float height = 1.0f + 0.8f * std::cos(angle) + 0.4f * std::sin(3.0f * angle);
        cloud.push_back(pcl::PointXYZ{radius * std::cos(angle), radius * std::sin(angle), height});
    }
    return cloud;
}

TEST(ScanContextTest, IdenticalCloudHasZeroDistance) {
    const auto config = make_config();
    const auto cloud = make_asymmetric_room();
    const auto desc = ScanContext::make(cloud, Eigen::Vector3f::Zero(), config);
    const auto [distance, shift] = ScanContext::compare(desc, desc);

    EXPECT_NEAR(distance, 0.0f, 1e-5f);
    EXPECT_EQ(shift, 0);
}

TEST(ScanContextTest, RecoversYawRotationShift) {
    const auto config = make_config();
    const auto cloud = make_asymmetric_room();
    const int expected_shift = 15; // 90 deg (60 sectors -> 6 deg/sector)
    const float yaw =
        static_cast<float>(expected_shift) / static_cast<float>(config.sectors) * 2.0f
        * std::numbers::pi_v<float>;

    ScanContext::PointCloud rotated;
    const Eigen::Affine3f transform{Eigen::AngleAxisf{yaw, Eigen::Vector3f::UnitZ()}};
    pcl::transformPointCloud(cloud, rotated, transform);

    const auto query = ScanContext::make(cloud, Eigen::Vector3f::Zero(), config);
    const auto candidate = ScanContext::make(rotated, Eigen::Vector3f::Zero(), config);
    const auto [distance, shift] = ScanContext::compare(query, candidate);

    EXPECT_LT(distance, 0.05f);
    EXPECT_EQ(shift, expected_shift);
}

TEST(ScanContextTest, RejectsSparseOverlapBelowMinValidColumns) {
    const auto config = make_config();
    ScanContext::Descriptor sparse = ScanContext::Descriptor::Zero(config.rings, config.sectors);
    sparse(5, 0) = 1.5f;
    sparse(6, 1) = 2.0f;

    // 仅有 2 列非零，低于默认门限 6，应返回最大距离 1.0
    const auto [distance, _] = ScanContext::compare(sparse, sparse);
    EXPECT_FLOAT_EQ(distance, 1.0f);
}

} // namespace
