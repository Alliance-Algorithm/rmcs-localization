#include "localization/global_relocalizer.hh"
#include "localization/prior_map.hh"
#include "mapping/map_bundle.hh"
#include "tools/cleanup_visibility.hh"

#include <gtest/gtest.h>
#include <pcl/io/pcd_io.h>

#include <chrono>
#include <filesystem>

namespace {

using namespace rmcs;

struct TempDir {
    std::filesystem::path path;

    explicit TempDir(const char* tag) {
        const auto stamp = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path()
             / ("rmcs_loc_test_" + std::string{tag} + "_" + std::to_string(stamp));
        std::filesystem::create_directories(path);
    }

    ~TempDir() {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
    }
};

auto make_sc_config() -> ScanContext::Config {
    return {
        .rings = 10,
        .sectors = 24,
        .max_radius = 12.0f,
        .min_height = 0.2f,
        .max_height = 3.0f,
        .base_height = 0.04f,
    };
}

TEST(MapToolsTest, DescriptorBankRoundTripAndBundleLoading) {
    TempDir tmp{"bundle"};
    const auto sc = make_sc_config();

    pcl::PointCloud<pcl::PointXYZ> map_cloud;
    // 地面 + 四周墙面，确保存在可站立地面格
    for (int x = -3; x <= 3; ++x) {
        for (int y = -3; y <= 3; ++y) {
            map_cloud.push_back(pcl::PointXYZ{static_cast<float>(x), static_cast<float>(y), 0.0f});
        }
    }
    for (int i = -4; i <= 4; ++i) {
        for (float z = 0.3f; z <= 2.0f; z += 0.3f) {
            map_cloud.push_back(pcl::PointXYZ{4.0f, static_cast<float>(i), z});
            map_cloud.push_back(pcl::PointXYZ{-4.0f, static_cast<float>(i), z});
            map_cloud.push_back(pcl::PointXYZ{static_cast<float>(i), 4.0f, z});
        }
    }

    const auto built = GlobalRelocalizer::build_entries(map_cloud, sc, 1.0f);
    ASSERT_FALSE(built.empty());

    ASSERT_EQ(pcl::io::savePCDFileBinaryCompressed((tmp.path / "map.pcd").string(), map_cloud), 0);
    save_descriptor_bank(tmp.path / "scan_context.bin", sc, built);

    // 1. 直接读取并验证一致性
    const auto loaded = load_descriptor_bank(tmp.path / "scan_context.bin", sc);
    ASSERT_TRUE(loaded.has_value());
    ASSERT_EQ(loaded->size(), built.size());
    EXPECT_TRUE(loaded->front().origin.isApprox(built.front().origin, 1e-5f));

    // 2. 配置不匹配时拒绝加载
    auto bad_sc = sc;
    bad_sc.sectors += 4;
    EXPECT_FALSE(load_descriptor_bank(tmp.path / "scan_context.bin", bad_sc).has_value());

    // 3. PriorMap + GlobalRelocalizer 直接从地图包目录加载
    PriorMap prior_map{tmp.path.string()};
    ASSERT_TRUE(prior_map.bundle_dir().has_value());

    GlobalRelocalizer reloc;
    reloc.initialize({.descriptor = sc, .grid_resolution = 1.0f}, prior_map);
    EXPECT_TRUE(reloc.loaded_from_bundle());
    EXPECT_EQ(reloc.size(), built.size());
}

TEST(MapToolsTest, KeyframeBundleRoundTripAndDynamicCleanup) {
    TempDir tmp{"cleanup"};

    // 构造 6 帧静止视角观测：远处 x=6.0 是静态墙，第 0 帧在 x=2.0 处出现动态障碍点，
    // 第 1..5 帧动态障碍消失、射线穿过 x=2.0 打到 x=6.0 的墙，从而把 x=2.0 判为动态残影并清除
    std::vector<BundleKeyframe> frames;
    for (int f = 0; f < 6; ++f) {
        auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        // 静态墙（覆盖 3x3 邻域，确保自由空间射线穿透 x=2.0 及其 26 邻域）
        for (float y = -1.2f; y <= 1.2f; y += 0.1f) {
            for (float z = -0.8f; z <= 0.8f; z += 0.1f) {
                cloud->push_back(pcl::PointXYZ{6.0f, y, z});
            }
        }
        // 仅第 0 帧在 (2.0, 0.0, 0.0) 处放置动态点
        if (f == 0) {
            cloud->push_back(pcl::PointXYZ{2.0f, 0.0f, 0.0f});
        }
        frames.push_back({
            .index = f,
            .timestamp = static_cast<double>(f),
            .pose = Eigen::Isometry3d::Identity(),
            .cloud = std::move(cloud),
        });
    }

    const auto raw_dir = tmp.path / "raw";
    save_keyframe_bundle(raw_dir, frames, 0.1);
    const auto reloaded = load_keyframe_bundle(raw_dir);
    ASSERT_EQ(reloaded.size(), frames.size());

    tools::cleanup::Config cfg;
    cfg.voxel_resolution = 0.2;
    cfg.raycast_range = 10.0;
    cfg.free_observations = 3;
    cfg.threads = 2;

    const auto cleaned = tools::cleanup::clean_frames(reloaded, cfg);
    EXPECT_GT(cleaned.statistics.removed_points, 0u);
    EXPECT_EQ(cleaned.frames.size(), reloaded.size());

    // 确认第 0 帧中 (2.0, 0.0, 0.0) 的动态点已被清除，静态墙点仍保留
    bool found_dynamic = false;
    bool found_wall = false;
    for (const auto& pt : *cleaned.frames[0].cloud) {
        if (std::abs(pt.x - 2.0f) < 0.1f && std::abs(pt.y) < 0.1f && std::abs(pt.z) < 0.1f) {
            found_dynamic = true;
        }
        if (std::abs(pt.x - 6.0f) < 0.1f) {
            found_wall = true;
        }
    }
    EXPECT_FALSE(found_dynamic);
    EXPECT_TRUE(found_wall);
}

} // namespace
