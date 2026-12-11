// Derived from z-localization / FreeDOM, Copyright (c) 2025 Chen Li.
#include "tools/cleanup_visibility.hh"

#include <algorithm>
#include <array>
#include <bitset>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <unordered_map>
#include <utility>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace rmcs::tools::cleanup {

namespace {

using Index = Eigen::Vector3i;

struct IndexHash {
    auto operator()(const Index& index) const -> std::size_t {
        return static_cast<std::uint32_t>(index.x()) * 73856093U
             ^ static_cast<std::uint32_t>(index.y()) * 19349663U
             ^ static_cast<std::uint32_t>(index.z()) * 83492791U;
    }
};

struct Grid {
    static constexpr int kPageBits = 3;
    static constexpr int kSubcellBits = 2;
    static constexpr int kPageSide = 1 << kPageBits;
    static constexpr int kSubcellSide = 1 << kSubcellBits;
    static constexpr std::size_t kCellsPerPage = kPageSide * kPageSide * kPageSide;
    static constexpr std::size_t kSubcellsPerCell = kSubcellSide * kSubcellSide * kSubcellSide;

    const double resolution;
    const double inverse;
    const double sub_inverse;

    explicit Grid(double size)
        : resolution{size}
        , inverse{1.0 / size}
        , sub_inverse{static_cast<double>(kSubcellSide) / size} {}

    auto cell(const Eigen::Vector3d& point) const -> Index {
        return (point * inverse).array().floor().cast<int>();
    }

    auto subcell(const Eigen::Vector3d& point) const -> Index {
        return (point * sub_inverse).array().floor().cast<int>();
    }

    static auto page(const Index& cell) -> Index {
        Index result;
        for (int axis = 0; axis < 3; ++axis) {
            const std::int64_t value = cell[axis];
            result[axis] = static_cast<int>(
                value >= 0 ? value / kPageSide : -((-value + kPageSide - 1) / kPageSide));
        }
        return result;
    }

    static auto offset(const Index& cell) -> std::size_t {
        constexpr unsigned mask = kPageSide - 1;
        return ((static_cast<unsigned>(cell.x()) & mask) << (2 * kPageBits))
             | ((static_cast<unsigned>(cell.y()) & mask) << kPageBits)
             | (static_cast<unsigned>(cell.z()) & mask);
    }

    static auto sub_offset(const Index& subcell) -> std::size_t {
        constexpr unsigned mask = kSubcellSide - 1;
        return ((static_cast<unsigned>(subcell.x()) & mask) << (2 * kSubcellBits))
             | ((static_cast<unsigned>(subcell.y()) & mask) << kSubcellBits)
             | (static_cast<unsigned>(subcell.z()) & mask);
    }

    static auto coordinate(const Index& page, std::size_t offset) -> Index {
        constexpr unsigned mask = kPageSide - 1;
        return page * kPageSide
             + Index{
                   static_cast<int>(offset >> (2 * kPageBits)),
                   static_cast<int>((offset >> kPageBits) & mask),
                   static_cast<int>(offset & mask)};
    }
};

auto neighbors() -> const std::array<Index, 26>& {
    static const std::array<Index, 26> offsets{
        Index{-1, 0, 0},  Index{1, 0, 0},   Index{0, -1, 0},  Index{0, 1, 0},    Index{0, 0, -1},
        Index{0, 0, 1},   Index{-1, -1, 0}, Index{-1, 1, 0},  Index{1, -1, 0},   Index{1, 1, 0},
        Index{0, -1, -1}, Index{0, 1, -1},  Index{0, -1, 1},  Index{0, 1, 1},    Index{-1, 0, -1},
        Index{1, 0, -1},  Index{-1, 0, 1},  Index{1, 0, 1},   Index{-1, -1, -1}, Index{-1, 1, -1},
        Index{-1, -1, 1}, Index{-1, 1, 1},  Index{1, -1, -1}, Index{1, 1, -1},   Index{1, -1, 1},
        Index{1, 1, 1}};
    return offsets;
}

class Ray {
public:
    Ray(const Eigen::Vector3d& origin, const Eigen::Vector3d& end, const Grid& grid)
        : index_{grid.cell(origin)} {
        const Eigen::Vector3d velocity = end - origin;
        for (int axis = 0; axis < 3; ++axis) {
            const double speed = velocity[axis];
            step_[axis] = speed > 0.0 ? 1 : (speed < 0.0 ? -1 : 0);
            stride_[axis] = speed == 0.0 ? 1.0 : grid.resolution / std::abs(speed);
            const double boundary =
                (static_cast<double>(index_[axis]) + (speed > 0.0 ? 1.0 : 0.0)) * grid.resolution;
            next_[axis] = speed == 0.0 ? 1.0 : std::max(0.0, (boundary - origin[axis]) / speed);
        }
    }

    auto index() const -> const Index& { return index_; }

    auto advance() -> bool {
        const int axis =
            (next_[0] < next_[1] && next_[0] < next_[2]) ? 0 : (next_[1] < next_[2] ? 1 : 2);
        index_[axis] += step_[axis];
        next_[axis] += stride_[axis];
        return next_[0] < 1.0 || next_[1] < 1.0 || next_[2] < 1.0;
    }

private:
    Index index_, step_;
    Eigen::Vector3d stride_, next_;
};

enum class Level : std::uint8_t { Static, Aggressive, Moderate, Conservative };
enum class Label { Unknown, Static, Dynamic };

struct ScanCell {
    Index index;
    Eigen::Vector3d center;
    std::vector<std::size_t> points;
    Level level{Level::Static};
};

struct Scan {
    std::vector<Eigen::Vector3d> points;
    std::vector<ScanCell> cells;
    std::unordered_map<Index, std::size_t, IndexHash> lookup;
    std::unordered_map<Index, std::bitset<Grid::kCellsPerPage>, IndexHash> occupied;

    Scan(std::vector<Eigen::Vector3d> world_points, const Grid& grid)
        : points{std::move(world_points)} {
        cells.reserve(points.size());
        lookup.reserve(points.size());
        for (std::size_t i = 0; i < points.size(); ++i) {
            const Index index = grid.cell(points[i]);
            const auto [found, inserted] = lookup.emplace(index, cells.size());
            if (inserted) {
                cells.push_back({index, points[i], {i}, Level::Static});
                occupied[Grid::page(index)].set(Grid::offset(index));
            } else {
                auto& cell = cells[found->second];
                const auto count = static_cast<double>(cell.points.size());
                cell.center =
                    (count / (count + 1.0)) * cell.center + (1.0 / (count + 1.0)) * points[i];
                cell.points.push_back(i);
            }
        }
    }

    auto find(const Index& index) -> ScanCell* {
        const auto it = lookup.find(index);
        return it == lookup.end() ? nullptr : &cells[it->second];
    }
};

template <class Accept>
auto expand(const std::vector<Index>& seeds, Accept accept) -> std::vector<Index> {
    std::vector<Index> accepted;
    for (const auto& seed : seeds) {
        for (const auto& delta : neighbors()) {
            const Index idx = seed + delta;
            if (accept(idx)) {
                accepted.push_back(idx);
            }
        }
    }
    return accepted;
}

class VisibilityMap {
public:
    explicit VisibilityMap(const Config& config)
        : config_{config}
        , grid_{config.voxel_resolution} {}

    auto integrate(Scan& scan, const Eigen::Vector3d& origin, std::uint32_t sequence) -> void {
        classify_scan(scan);
        refine_history(estimate_free_space(scan, origin));
        store_scan(scan, sequence);
    }

    auto classify(const Eigen::Vector3d& point) const -> Label {
        const auto* cell = surface(grid_.cell(point));
        if (!cell) {
            return Label::Unknown;
        }
        const auto& sample = cell->samples[Grid::sub_offset(grid_.subcell(point))];
        if (sample.frame == kNoFrame) {
            return Label::Unknown;
        }
        return sample.level == Level::Static ? Label::Static : Label::Dynamic;
    }

private:
    struct Evidence {
        std::uint32_t free_count{0};
        std::uint32_t occupied_count{0};
        bool free{false};
    };

    struct FreePage {
        std::array<Evidence, Grid::kCellsPerPage> cells{};
        std::size_t confirmed{0};
    };

    static constexpr std::uint32_t kRecoveryObservations = 20;
    static constexpr std::uint32_t kNoFrame = std::numeric_limits<std::uint32_t>::max();

    struct Contribution {
        std::uint32_t frame{kNoFrame};
        Level level{Level::Static};
    };

    struct Surface {
        std::array<Contribution, Grid::kSubcellsPerCell> samples{};
        auto contains(std::uint32_t frame) const -> bool {
            return std::ranges::any_of(
                samples, [frame](const Contribution& s) { return s.frame == frame; });
        }
    };

    struct SurfacePage {
        std::array<std::unique_ptr<Surface>, Grid::kCellsPerPage> cells{};
    };

    using Levels = std::unordered_map<Index, Level, IndexHash>;
    using Traversed = std::unordered_map<Index, std::bitset<Grid::kCellsPerPage>, IndexHash>;

    auto evidence(const Index& cell) -> Evidence* {
        const auto it = free_.find(Grid::page(cell));
        return it == free_.end() ? nullptr : &it->second.cells[Grid::offset(cell)];
    }

    auto evidence(const Index& cell) const -> const Evidence* {
        const auto it = free_.find(Grid::page(cell));
        return it == free_.end() ? nullptr : &it->second.cells[Grid::offset(cell)];
    }

    auto surface(const Index& cell) -> Surface* {
        const auto it = surfaces_.find(Grid::page(cell));
        return it == surfaces_.end() ? nullptr : it->second.cells[Grid::offset(cell)].get();
    }

    auto surface(const Index& cell) const -> const Surface* {
        const auto it = surfaces_.find(Grid::page(cell));
        return it == surfaces_.end() ? nullptr : it->second.cells[Grid::offset(cell)].get();
    }

    auto revoke(const Index& cell) -> void {
        const auto it = free_.find(Grid::page(cell));
        if (it == free_.end()) {
            return;
        }
        auto& entry = it->second.cells[Grid::offset(cell)];
        if (entry.free) {
            entry.free = false;
            --it->second.confirmed;
        }
    }

    auto classify_scan(Scan& scan) -> void {
        std::vector<Index> seeds;
        std::vector<Index> recover;
        for (auto& cell : scan.cells) {
            auto* entry = evidence(cell.index);
            if (!entry) {
                continue;
            }
            ++entry->occupied_count;
            entry->free_count = 0;
            if (entry->free) {
                cell.level = Level::Conservative;
                seeds.push_back(cell.index);
            }
            if (entry->occupied_count >= kRecoveryObservations) {
                revoke(cell.index);
                recover.push_back(cell.index);
            }
        }

        const auto grow = [&](const std::vector<Index>& input, Level level) {
            return expand(input, [&](const Index& idx) {
                auto* cell = scan.find(idx);
                if (!cell || cell->level >= level) {
                    return false;
                }
                cell->level = level;
                return true;
            });
        };
        const auto moderate = grow(seeds, Level::Moderate);
        const auto aggressive = grow(moderate, Level::Aggressive);
        grow(aggressive, Level::Aggressive);

        for (const auto& cell : recover) {
            for (const auto& delta : neighbors()) {
                revoke(cell + delta);
            }
        }
    }

    auto estimate_free_space(const Scan& scan, const Eigen::Vector3d& origin)
        -> std::vector<Index> {
        const std::size_t workers =
            std::max<std::size_t>(1, std::min(scan.cells.size(), static_cast<std::size_t>(config_.threads)));
        std::vector<Traversed> partial(workers);

#ifdef _OPENMP
#pragma omp parallel for num_threads(static_cast<int>(workers)) schedule(static)
#endif
        for (int w = 0; w < static_cast<int>(workers); ++w) {
            const auto worker = static_cast<std::size_t>(w);
            auto& visited = partial[worker];
            const std::size_t begin = worker * scan.cells.size() / workers;
            const std::size_t end = (worker + 1) * scan.cells.size() / workers;
            for (std::size_t i = begin; i < end; ++i) {
                Eigen::Vector3d endpoint = scan.cells[i].center;
                const Eigen::Vector3d delta = endpoint - origin;
                if (delta.squaredNorm() > config_.raycast_range * config_.raycast_range) {
                    endpoint = origin + delta * (config_.raycast_range / delta.norm());
                }
                Ray ray{origin, endpoint, grid_};
                Index prev_page = Index::Zero();
                bool cached = false;
                const std::bitset<Grid::kCellsPerPage>* occupied_bits = nullptr;
                std::bitset<Grid::kCellsPerPage>* crossed_bits = nullptr;
                do {
                    const auto& cell = ray.index();
                    const Index p = Grid::page(cell);
                    if (!cached || p != prev_page) {
                        prev_page = p;
                        cached = true;
                        const auto hit = scan.occupied.find(p);
                        occupied_bits = hit == scan.occupied.end() ? nullptr : &hit->second;
                        const auto trav = visited.find(p);
                        crossed_bits = trav == visited.end() ? nullptr : &trav->second;
                    }
                    const auto off = Grid::offset(cell);
                    if (occupied_bits && (*occupied_bits)[off]) {
                        break;
                    }
                    if (!crossed_bits) {
                        crossed_bits = &visited[p];
                    }
                    crossed_bits->set(off);
                } while (ray.advance());
            }
        }

        Traversed traversed;
        for (const auto& part : partial) {
            for (const auto& [idx, bits] : part) {
                traversed[idx] |= bits;
            }
        }

        struct Update {
            Index index;
            const std::bitset<Grid::kCellsPerPage>* bits;
            FreePage* page;
            std::vector<std::size_t> candidates;
            std::vector<Index> confirmed;
        };
        std::vector<Update> updates;
        updates.reserve(traversed.size());
        for (const auto& [idx, bits] : traversed) {
            auto& page = free_[idx];
            if (page.confirmed != page.cells.size()) {
                updates.push_back({idx, &bits, &page, {}, {}});
            }
        }

        const auto required = static_cast<unsigned>(config_.free_observations);
#ifdef _OPENMP
#pragma omp parallel for num_threads(config_.threads) schedule(static)
#endif
        for (int i = 0; i < static_cast<int>(updates.size()); ++i) {
            auto& upd = updates[static_cast<std::size_t>(i)];
            for (std::size_t off = 0; off < Grid::kCellsPerPage; ++off) {
                if (!(*upd.bits)[off]) {
                    continue;
                }
                auto& cell = upd.page->cells[off];
                ++cell.free_count;
                cell.occupied_count = 0;
                if (!cell.free && cell.free_count >= required) {
                    upd.candidates.push_back(off);
                }
            }
        }

#ifdef _OPENMP
#pragma omp parallel for num_threads(config_.threads) schedule(static)
#endif
        for (int i = 0; i < static_cast<int>(updates.size()); ++i) {
            auto& upd = updates[static_cast<std::size_t>(i)];
            for (const auto off : upd.candidates) {
                const Index idx = Grid::coordinate(upd.index, off);
                const bool observed = std::ranges::all_of(neighbors(), [&](const Index& delta) {
                    const auto* n = evidence(idx + delta);
                    return n && n->free_count >= required;
                });
                if (observed) {
                    upd.page->cells[off].free = true;
                    ++upd.page->confirmed;
                    upd.confirmed.push_back(idx);
                }
            }
        }

        std::vector<Index> confirmed;
        for (const auto& upd : updates) {
            confirmed.insert(confirmed.end(), upd.confirmed.begin(), upd.confirmed.end());
        }
        return confirmed;
    }

    auto refine_history(const std::vector<Index>& newly_free) -> void {
        std::unordered_map<std::uint32_t, Levels> observations;
        for (const auto& idx : newly_free) {
            const auto* cell = surface(idx);
            if (!cell) {
                continue;
            }
            for (const auto& s : cell->samples) {
                if (s.frame != kNoFrame) {
                    observations[s.frame][idx] = Level::Conservative;
                }
            }
        }

        for (auto& [frame, levels] : observations) {
            std::vector<Index> seeds;
            seeds.reserve(levels.size());
            for (const auto& [idx, _] : levels) {
                seeds.push_back(idx);
            }
            const auto grow = [&](const std::vector<Index>& input, Level level) {
                return expand(input, [&](const Index& idx) {
                    if (levels.contains(idx)) {
                        return false;
                    }
                    const auto* cell = surface(idx);
                    if (!cell || !cell->contains(frame)) {
                        return false;
                    }
                    levels.emplace(idx, level);
                    return true;
                });
            };
            const auto moderate = grow(seeds, Level::Moderate);
            grow(moderate, Level::Aggressive);
            for (const auto& [idx, level] : levels) {
                for (auto& sample : surface(idx)->samples) {
                    if (sample.frame == frame && sample.level < level) {
                        sample.level = level;
                    }
                }
            }
        }
    }

    auto store_scan(const Scan& scan, std::uint32_t sequence) -> void {
        for (const auto& cell : scan.cells) {
            auto& surf = surfaces_[Grid::page(cell.index)].cells[Grid::offset(cell.index)];
            if (!surf) {
                surf = std::make_unique<Surface>();
            }
            for (const auto pt_idx : cell.points) {
                auto& sample = surf->samples[Grid::sub_offset(grid_.subcell(scan.points[pt_idx]))];
                if (sample.frame == kNoFrame
                    || (sample.frame != sequence && sample.level > cell.level)) {
                    sample = {sequence, cell.level};
                }
            }
        }
    }

    Config config_;
    Grid grid_;
    std::unordered_map<Index, FreePage, IndexHash> free_;
    std::unordered_map<Index, SurfacePage, IndexHash> surfaces_;
};

auto lidar_pose(const BundleKeyframe& frame, const Eigen::Vector3d& lidar_origin)
    -> Eigen::Isometry3d {
    Eigen::Isometry3d pose = frame.pose;
    pose.translate(lidar_origin);
    return pose;
}

} // namespace

auto validate_config(const Config& config) -> void {
    if (!std::isfinite(config.voxel_resolution) || config.voxel_resolution < 0.05
        || config.voxel_resolution > 2.0 || !std::isfinite(config.raycast_range)
        || config.raycast_range < config.voxel_resolution || config.raycast_range > 200.0
        || config.free_observations < 1 || config.free_observations > 1000 || config.threads < 1
        || config.threads > 32 || !config.lidar_origin.allFinite()) {
        throw std::invalid_argument{"invalid offline map cleanup configuration"};
    }
}

auto clean_frames(
    const std::vector<BundleKeyframe>& frames, const Config& config,
    const ProgressCallback& progress) -> Result {
    validate_config(config);
    if (frames.empty()) {
        throw std::invalid_argument{"map cleanup requires a nonempty keyframe sequence"};
    }

    const auto start = std::chrono::steady_clock::now();
    const Grid grid{config.voxel_resolution};
    VisibilityMap map{config};

    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        if (!frame.cloud || frame.cloud->empty() || !frame.pose.matrix().allFinite()) {
            throw std::invalid_argument{"map cleanup encountered empty cloud or invalid pose"};
        }
        const auto pose = lidar_pose(frame, config.lidar_origin);
        std::vector<Eigen::Vector3d> world_points;
        world_points.reserve(frame.cloud->size());
        for (const auto& pt : *frame.cloud) {
            const Eigen::Vector3d local{
                static_cast<double>(pt.x) - config.lidar_origin.x(),
                static_cast<double>(pt.y) - config.lidar_origin.y(),
                static_cast<double>(pt.z) - config.lidar_origin.z()};
            if (!local.allFinite()) {
                continue;
            }
            world_points.push_back(pose * local);
        }
        Scan scan{std::move(world_points), grid};
        map.integrate(scan, pose.translation(), static_cast<std::uint32_t>(i));
        if (progress) {
            progress("integrate", i + 1, frames.size());
        }
    }

    Result result;
    result.statistics.input_frames = frames.size();
    result.frames.reserve(frames.size());
    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        const auto pose = lidar_pose(frame, config.lidar_origin);
        auto filtered = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        filtered->reserve(frame.cloud->size());

        for (const auto& pt : *frame.cloud) {
            const Eigen::Vector3d local{
                static_cast<double>(pt.x) - config.lidar_origin.x(),
                static_cast<double>(pt.y) - config.lidar_origin.y(),
                static_cast<double>(pt.z) - config.lidar_origin.z()};
            if (!local.allFinite()) {
                continue;
            }
            const auto label = map.classify(pose * local);
            ++result.statistics.input_points;
            if (label == Label::Dynamic) {
                ++result.statistics.removed_points;
            } else {
                filtered->push_back(pt);
                if (label == Label::Unknown) {
                    ++result.statistics.unclassified_points;
                }
            }
        }

        if (!filtered->empty()) {
            result.frames.push_back({
                .index = static_cast<int>(result.frames.size()),
                .timestamp = frame.timestamp,
                .pose = frame.pose,
                .cloud = std::move(filtered),
            });
        }
        if (progress) {
            progress("filter", i + 1, frames.size());
        }
    }

    if (result.frames.empty()) {
        throw std::runtime_error{"map cleanup removed every keyframe; refusing an empty map"};
    }
    result.statistics.output_frames = result.frames.size();
    result.statistics.elapsed_seconds =
        std::chrono::duration<double>{std::chrono::steady_clock::now() - start}.count();
    return result;
}

} // namespace rmcs::tools::cleanup
