#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <deque>
#include <memory>

namespace rmcs {

// odom 系下的滑动点云窗口：Mid360 单帧过稀，配准前需叠加最近一段时间的帧
class ScanWindow {
public:
    using PointCloud = pcl::PointCloud<pcl::PointXYZ>;

    explicit ScanWindow(double capacity)
        : capacity{capacity} {}

    auto push(double stamp, std::shared_ptr<const PointCloud> cloud) -> void {
        frames.push_back({stamp, std::move(cloud)});
        // 保留一帧早于边界的数据，数据足够时 covers(capacity) 必然成立
        while (frames.size() > 1 && frames[1].stamp <= stamp - capacity) {
            frames.pop_front();
        }
    }

    auto clear() -> void { frames.clear(); }

    auto covers(double duration) const -> bool {
        return !frames.empty() && frames.back().stamp - frames.front().stamp >= duration;
    }

    auto latest_stamp() const -> double { return frames.back().stamp; }

    auto merge(double duration) const -> PointCloud {
        auto merged = PointCloud{};
        for (const auto& frame : frames) {
            if (frame.stamp >= latest_stamp() - duration) {
                merged += *frame.cloud;
            }
        }
        return merged;
    }

private:
    struct Frame {
        double stamp;
        std::shared_ptr<const PointCloud> cloud;
    };

    double capacity;
    std::deque<Frame> frames;
};

} // namespace rmcs
