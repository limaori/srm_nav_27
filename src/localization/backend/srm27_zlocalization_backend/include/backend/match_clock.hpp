#pragma once

#include <cstdint>
#include <optional>

namespace backend {

/// 裁判阶段确定起点，节点时钟推进时间。仿真暂停时不消耗比赛秒数。
class MatchClock {
public:
    void observe(bool running, int type, int remaining, std::int64_t now_ns) {
        if (!running) {
            start_.reset();
            last_ = now_ns;
            saw_preparation_ = true;
            return;
        }
        if (now_ns < last_ || type != type_ || remaining > remaining_ + 5)
            start_.reset();
        last_ = now_ns;
        if (!start_) {
            // 只在中途接入时回推。正常开赛以 RUNNING 边沿为准，避免整秒倒计时提前触发。
            const int total = type == 4 ? 300 : type == 1 ? 420 : 0;
            const int elapsed = !saw_preparation_ && remaining > 0 && remaining <= total
                                    ? total - remaining : 0;
            start_ = now_ns - elapsed * 1000000000LL;
        }
        saw_preparation_ = false;
        type_ = type;
        remaining_ = remaining;
    }

    std::optional<double> elapsed(std::int64_t now_ns) {
        if (now_ns < last_) {
            start_.reset();
            saw_preparation_ = true;
        }
        last_ = now_ns;
        if (!start_) return std::nullopt;
        return static_cast<double>(now_ns - *start_) * 1e-9;
    }

private:
    std::optional<std::int64_t> start_;
    std::int64_t last_ = 0;
    int type_ = 0;
    int remaining_ = 0;
    bool saw_preparation_ = false;
};

}  // namespace backend
