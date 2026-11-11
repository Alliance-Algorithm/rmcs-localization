#include "mapping/keyframe_graph.hh"
#include "util/parameter.hh"

#include <Eigen/SparseCholesky>
#include <Eigen/SparseCore>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include <algorithm>
#include <cmath>
#include <format>
#include <limits>
#include <numbers>

namespace rmcs {

namespace {

constexpr auto kRadian = std::numbers::pi / 180.0;

auto to_double(const Eigen::Isometry3f& transform) -> Eigen::Isometry3d {
    return Eigen::Isometry3d{transform.matrix().cast<double>()};
}

auto to_float(const Eigen::Isometry3d& transform) -> Eigen::Isometry3f {
    return Eigen::Isometry3f{transform.matrix().cast<float>()};
}

auto diagonal_covariance(double rotation_sigma, double translation_sigma) -> lie::Matrix6 {
    const auto r = rotation_sigma * rotation_sigma;
    const auto t = translation_sigma * translation_sigma;
    return (lie::Vector6{} << r, r, r, t, t, t).finished().asDiagonal();
}

} // namespace

auto KeyframeGraph::initialize(rclcpp::Node& node) -> void {
    auto p = util::quick_paramtetr_reader{node};

    registration.initialize(node, "loop_closure.registration");
    descriptor_config = ScanContext::read_config(node);

    keyframe_distance = p("loop_closure.keyframe.distance", double{});
    keyframe_angle = p("loop_closure.keyframe.angle", double{}) * kRadian;
    keyframe_voxel = p("loop_closure.keyframe.voxel", float{});
    min_index_gap = static_cast<std::size_t>(p("loop_closure.min_index_gap", int{}));
    search_radius = p("loop_closure.search_radius", double{});
    relocalization_radius = p("loop_closure.relocalization_radius", double{});
    max_descriptor_distance = p("loop_closure.max_descriptor_distance", float{});
    verify_candidates = static_cast<std::size_t>(p("loop_closure.verify_candidates", int{}));
    registration_iterations = p("loop_closure.iterations", int{});
    max_fitness = p("loop_closure.max_fitness", double{});
    min_inlier_ratio = p("loop_closure.min_inlier_ratio", double{});
    optimization_iterations = p("loop_closure.optimization_iterations", int{});
    dcs_threshold = p("loop_closure.dcs_threshold", double{});

    // 里程计边的噪声与漂移滤波共用同一套 Point-LIO 漂移模型
    translation_drift_per_meter = p("filter.drift.translation_per_meter", double{});
    rotation_drift_per_meter = p("filter.drift.rotation_per_meter", double{}) * kRadian;
    rotation_drift_per_radian = p("filter.drift.rotation_per_radian", double{}) * kRadian;
    min_translation_sigma = p("loop_closure.min_odometry_sigma.translation", double{});
    min_rotation_sigma = p("loop_closure.min_odometry_sigma.rotation", double{}) * kRadian;

    loop_covariance = diagonal_covariance(
        p("loop_closure.loop_sigma.rotation", double{}) * kRadian,
        p("loop_closure.loop_sigma.translation", double{}));
    bridge_covariance = diagonal_covariance(
        p("loop_closure.bridge_sigma.rotation", double{}) * kRadian,
        p("loop_closure.bridge_sigma.translation", double{}));
}

auto KeyframeGraph::reset(const Eigen::Isometry3f& world_from_odom) -> void {
    anchor_world_from_odom = to_double(world_from_odom);
    keyframes.clear();
    edges.clear();
}

auto KeyframeGraph::needs_keyframe(const Eigen::Isometry3f& odom_from_base) const -> bool {
    if (keyframes.empty()) {
        return true;
    }
    const auto motion = Eigen::Isometry3d{
        keyframes.back().odom_from_level.inverse() * lie::level(to_double(odom_from_base))};
    return motion.translation().norm() >= keyframe_distance
        || Eigen::AngleAxisd{motion.linear()}.angle() >= keyframe_angle;
}

auto KeyframeGraph::add_keyframe(const PointCloud& scan, const Eigen::Isometry3f& odom_from_base)
    -> Update {
    auto current = make_keyframe(scan, odom_from_base);
    if (keyframes.empty()) {
        current.world_from_level = anchor_world_from_odom * current.odom_from_level;
        keyframes.push_back(std::move(current));
        return {latest_world_from_odom(), std::nullopt};
    }

    const auto& previous = keyframes.back();
    const auto motion = Eigen::Isometry3d{previous.odom_from_level.inverse() * current.odom_from_level};
    current.world_from_level = previous.world_from_level * motion;

    const auto index = keyframes.size();
    const auto end = index > min_index_gap ? index - min_index_gap : 0;
    const auto loop = find_loop(
        current, end, current.world_from_level.translation(), search_radius,
        current.world_from_level);

    current.covariance = odometry_covariance(motion);
    edges.push_back({index - 1, index, motion, current.covariance.inverse(), std::nullopt});
    keyframes.push_back(std::move(current));
    if (!loop) {
        return {latest_world_from_odom(), std::nullopt};
    }

    add_loop(*loop, index, chain_covariance(loop->index, index));
    optimize();
    return {latest_world_from_odom(), loop->index};
}

auto KeyframeGraph::relocalize(
    const PointCloud& scan, const Eigen::Isometry3f& odom_from_base, const Eigen::Vector3f& hint)
    -> std::expected<Update, std::string> {
    auto current = make_keyframe(scan, odom_from_base);
    const auto loop = find_loop(
        current, keyframes.size(), hint.cast<double>(), relocalization_radius, std::nullopt);
    if (!loop) {
        return std::unexpected{std::format(
            "no keyframe within {:.1f} m of hint passed verification", relocalization_radius)};
    }

    const auto index = keyframes.size();
    // 新 odom 系与图无里程计关联，接入处按桥接的不确定度计
    current.world_from_level = keyframes[loop->index].world_from_level * loop->from_to;
    current.covariance = bridge_covariance;
    keyframes.push_back(std::move(current));
    add_loop(*loop, index, bridge_covariance);
    optimize();
    return Update{latest_world_from_odom(), loop->index};
}

auto KeyframeGraph::bridge(
    const PointCloud& scan, const Eigen::Isometry3f& odom_from_base,
    const Eigen::Isometry3f& estimate) -> Update {
    auto current = make_keyframe(scan, odom_from_base);
    current.world_from_level = to_double(estimate) * current.odom_from_level;

    const auto index = keyframes.size();
    if (index > 0) {
        const auto from_to =
            Eigen::Isometry3d{keyframes.back().world_from_level.inverse() * current.world_from_level};
        current.covariance = bridge_covariance;
        edges.push_back({index - 1, index, from_to, bridge_covariance.inverse(), std::nullopt});
    }
    keyframes.push_back(std::move(current));
    return {latest_world_from_odom(), std::nullopt};
}

auto KeyframeGraph::make_keyframe(
    const PointCloud& scan, const Eigen::Isometry3f& odom_from_base) const -> Keyframe {
    const auto odom_from_level = lie::level(to_double(odom_from_base));

    auto leveled = PointCloud{};
    pcl::transformPointCloud(scan, leveled, to_float(odom_from_level.inverse()).matrix());

    auto cropped = std::make_shared<PointCloud>();
    for (const auto& point : leveled) {
        if (std::hypot(point.x, point.y) < descriptor_config.max_radius) {
            cropped->push_back(point);
        }
    }

    auto cloud = std::make_shared<PointCloud>();
    auto voxel_grid = pcl::VoxelGrid<pcl::PointXYZ>{};
    voxel_grid.setInputCloud(cropped);
    voxel_grid.setLeafSize(keyframe_voxel, keyframe_voxel, keyframe_voxel);
    voxel_grid.filter(*cloud);

    const auto ground = Eigen::Vector3f{0.0f, 0.0f, -descriptor_config.base_height};
    return {
        .world_from_level = Eigen::Isometry3d::Identity(),
        .odom_from_level = odom_from_level,
        .cloud = cloud,
        .descriptor = ScanContext::make(*cloud, ground, descriptor_config),
        .covariance = lie::Matrix6::Zero(),
    };
}

auto KeyframeGraph::find_loop(
    const Keyframe& current, std::size_t end, const Eigen::Vector3d& center, double radius,
    const std::optional<Eigen::Isometry3d>& estimate) -> std::optional<Loop> {
    struct Candidate {
        std::size_t index;
        float distance;
        int shift;
    };

    auto candidates = std::vector<Candidate>{};
    for (auto index = std::size_t{0}; index < end; ++index) {
        const auto& keyframe = keyframes[index];
        if ((keyframe.world_from_level.translation() - center).head<2>().norm() > radius) {
            continue;
        }
        const auto [distance, shift] = ScanContext::compare(current.descriptor, keyframe.descriptor);
        if (distance <= max_descriptor_distance) {
            candidates.push_back({index, distance, shift});
        }
    }

    const auto count = std::min(verify_candidates, candidates.size());
    std::ranges::partial_sort(
        candidates, candidates.begin() + static_cast<std::ptrdiff_t>(count), {},
        &Candidate::distance);
    candidates.resize(count);

    // 两个 level 系的原点都在 base_link 高度，没有位姿估计时仅以描述子的 yaw 作初值
    const auto sector_angle =
        2.0 * std::numbers::pi / static_cast<double>(descriptor_config.sectors);
    registration.register_scan(*current.cloud);

    auto best = std::optional<Loop>{};
    auto best_fitness = std::numeric_limits<double>::max();
    for (const auto& candidate : candidates) {
        const auto& keyframe = keyframes[candidate.index];
        const auto guess = estimate
                             ? Eigen::Isometry3d{keyframe.world_from_level.inverse() * *estimate}
                             : Eigen::Isometry3d{Eigen::AngleAxisd{
                                   candidate.shift * sector_angle, Eigen::Vector3d::UnitZ()}};

        registration.register_map(*keyframe.cloud);
        const auto result = registration.match(to_float(guess), registration_iterations);
        const auto inlier_ratio =
            static_cast<double>(result.inliers) / static_cast<double>(result.points);
        if (result.fitness > max_fitness || inlier_ratio < min_inlier_ratio
            || result.fitness >= best_fitness) {
            continue;
        }
        best_fitness = result.fitness;
        best = Loop{candidate.index, to_double(result.transformation)};
    }
    return best;
}

auto KeyframeGraph::add_loop(const Loop& loop, std::size_t index, const lie::Matrix6& predicted)
    -> void {
    edges.push_back({
        loop.index,
        index,
        loop.from_to,
        loop_covariance.inverse(),
        lie::Matrix6{(predicted + loop_covariance).inverse()},
    });
}

// Xf^-1 * Xt = Z(f+1) * ... * Z(t)，Z(k) 右乘扰动 d(k) 传到 to 处为 Ad((Z(k+1) * ... * Z(t))^-1) * d(k)
auto KeyframeGraph::chain_covariance(std::size_t from, std::size_t to) const -> lie::Matrix6 {
    auto covariance = lie::Matrix6{lie::Matrix6::Zero()};
    auto tail = Eigen::Isometry3d::Identity();
    for (auto index = to; index > from; --index) {
        const auto adjoint = lie::adjoint(tail.inverse());
        covariance += adjoint * keyframes[index].covariance * adjoint.transpose();
        tail = keyframes[index - 1].world_from_level.inverse() * keyframes[index].world_from_level
             * tail;
    }
    return covariance;
}

// 方差随运动量增长，并设下限，避免静止时生成的关键帧之间形成过强的刚性约束
auto KeyframeGraph::odometry_covariance(const Eigen::Isometry3d& motion) const -> lie::Matrix6 {
    const auto distance = motion.translation().norm();
    const auto angle = Eigen::AngleAxisd{motion.linear()}.angle();

    const auto rotation_variance = std::max(
        min_rotation_sigma * min_rotation_sigma,
        rotation_drift_per_meter * rotation_drift_per_meter * distance
            + rotation_drift_per_radian * rotation_drift_per_radian * angle);
    const auto translation_variance = std::max(
        min_translation_sigma * min_translation_sigma,
        translation_drift_per_meter * translation_drift_per_meter * distance);
    return diagonal_covariance(std::sqrt(rotation_variance), std::sqrt(translation_variance));
}

// 位姿图 Gauss-Newton：右乘扰动 X * Exp(d)，边误差 e = Log(Z^-1 * Xi^-1 * Xj)
// de/ddj = Jr^-1(e)，de/ddi = -Jr^-1(e) * Ad(Xj^-1 * Xi)；首个关键帧固定，不参与优化
// 回环边使用 DCS：s = min(1, 2Φ / (Φ + χ²))，χ² 按检验信息矩阵计算，信息矩阵按 s² 缩放
auto KeyframeGraph::optimize() -> void {
    const auto variables = keyframes.size() - 1;
    for (auto iteration = 0; iteration < optimization_iterations; ++iteration) {
        auto triplets = std::vector<Eigen::Triplet<double>>{};
        auto gradient = Eigen::VectorXd{Eigen::VectorXd::Zero(6 * static_cast<Eigen::Index>(variables))};

        auto add_block = [&](std::size_t row, std::size_t column, const lie::Matrix6& block) {
            if (row == 0 || column == 0) {
                return;
            }
            for (auto r = 0; r < 6; ++r) {
                for (auto c = 0; c < 6; ++c) {
                    triplets.emplace_back(
                        6 * static_cast<int>(row - 1) + r, 6 * static_cast<int>(column - 1) + c,
                        block(r, c));
                }
            }
        };
        auto add_gradient = [&](std::size_t index, const lie::Vector6& value) {
            if (index != 0) {
                gradient.segment<6>(6 * static_cast<Eigen::Index>(index - 1)) += value;
            }
        };

        for (const auto& edge : edges) {
            const auto& from = keyframes[edge.from].world_from_level;
            const auto& to = keyframes[edge.to].world_from_level;
            const auto error = lie::log(edge.from_to.inverse() * from.inverse() * to);
            const auto jacobian_to = lie::right_jacobian_inverse(error);
            const auto jacobian_from =
                lie::Matrix6{-jacobian_to * lie::adjoint(to.inverse() * from)};

            auto information = edge.information;
            if (edge.gate) {
                const auto chi2 = error.dot(*edge.gate * error);
                const auto scale = std::min(1.0, 2.0 * dcs_threshold / (dcs_threshold + chi2));
                information *= scale * scale;
            }

            add_block(edge.from, edge.from, jacobian_from.transpose() * information * jacobian_from);
            add_block(edge.from, edge.to, jacobian_from.transpose() * information * jacobian_to);
            add_block(edge.to, edge.from, jacobian_to.transpose() * information * jacobian_from);
            add_block(edge.to, edge.to, jacobian_to.transpose() * information * jacobian_to);
            add_gradient(edge.from, jacobian_from.transpose() * information * error);
            add_gradient(edge.to, jacobian_to.transpose() * information * error);
        }

        auto hessian = Eigen::SparseMatrix<double>{gradient.size(), gradient.size()};
        hessian.setFromTriplets(triplets.begin(), triplets.end());
        auto solver = Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>>{hessian};
        const auto delta = Eigen::VectorXd{solver.solve(-gradient)};
        if (solver.info() != Eigen::Success) {
            return;
        }

        for (auto index = std::size_t{1}; index < keyframes.size(); ++index) {
            auto& pose = keyframes[index].world_from_level;
            pose = pose * lie::exp(delta.segment<6>(6 * static_cast<Eigen::Index>(index - 1)));
        }
        if (delta.norm() < 1e-6) {
            return;
        }
    }
}

auto KeyframeGraph::latest_world_from_odom() const -> Eigen::Isometry3f {
    const auto& latest = keyframes.back();
    return to_float(latest.world_from_level * latest.odom_from_level.inverse());
}

} // namespace rmcs
