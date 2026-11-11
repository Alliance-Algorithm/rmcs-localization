#pragma once

#include <string>

namespace rmcs {

// 跟踪观测被拒绝的原因
// - WEAK：观测本身信息不足（点数过少、全方向退化），不说明当前估计有误，继续沿用里程计
// - CONFLICT：观测与当前估计矛盾，持续出现说明估计已偏离，需要重定位
struct Rejection {
    enum class Kind { WEAK, CONFLICT };

    Kind kind;
    std::string reason;
};

} // namespace rmcs
