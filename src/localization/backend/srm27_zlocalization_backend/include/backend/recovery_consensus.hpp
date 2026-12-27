/**
 * @file recovery_consensus.hpp
 * @brief 自动恢复的同代独立窗口确认。只保存变换，不缓存点云。
 */
#pragma once

#include <optional>
#include <cmath>
#include <vector>

#include "backend/math.hpp"
#include "backend/work.hpp"

namespace backend {

class RecoveryConsensus {
public:
    void clear() { candidates_.clear(); }

    /// 输入窗口不能重用上轮的点。跨状态、复位事务、代次或长间断必须重新确认。
    bool independent(const RecoveryWork &work) const {
        return candidates_.empty() || !sameRun(work) ||
               work.frame.timestamp - work.source_span_seconds > last_timestamp_ + 1.e-6;
    }

    /// 仅提供下一次配准初值。新窗口必须重新求解，不将旧点云计作新证据。
    std::optional<Eigen::Matrix4d> seed(const RecoveryWork &work) const {
        if (candidates_.empty() || !sameRun(work) || !independent(work)) return std::nullopt;
        return (candidates_.back() * work.frame.odom_pose).eval();
    }

    /// 在同一时刻、同一传感器位置比较所有变换，避免把持续自转算作配准不稳定。
    /// 返回已确认的窗口数。冲突由调用方按恢复失败处理，不能靠长期等待掩盖发散。
    int observe(const RecoveryWork &work, const Eigen::Matrix4d &map_from_odom,
                const CorrectionAnchorConfig &limits) {
        if (!map_from_odom.allFinite() || !work.frame.odom_pose.allFinite() ||
            !std::isfinite(work.frame.timestamp)) {
            clear();
            return 0;
        }
        if (!candidates_.empty() && !sameRun(work)) clear();
        if (!independent(work)) return static_cast<int>(candidates_.size());

        const Eigen::Matrix4d pose = map_from_odom * work.frame.odom_pose;
        for (const auto &previous : candidates_) {
            const Eigen::Matrix4d delta = (previous * work.frame.odom_pose).inverse() * pose;
            if (!delta.allFinite() ||
                delta.block<3, 1>(0, 3).norm() > limits.release_agree_translation ||
                rotationAngleFromMatrix(delta) > limits.release_agree_rotation_rad) {
                clear();
                return 0;
            }
        }
        identity_ = work.identity;
        last_timestamp_ = work.frame.timestamp;
        candidates_.push_back(map_from_odom);
        return static_cast<int>(candidates_.size());
    }

private:
    bool sameRun(const RecoveryWork &work) const {
        const auto &id = work.identity;
        return id.epoch == identity_.epoch && id.state_generation == identity_.state_generation &&
               id.reset_transaction_id == identity_.reset_transaction_id &&
               id.manual_request_id == identity_.manual_request_id &&
               id.status == identity_.status && work.frame.timestamp - last_timestamp_ <= 0.75;
    }

    RecoveryIdentity identity_;
    double last_timestamp_ = 0.0;
    std::vector<Eigen::Matrix4d> candidates_;
};

}  // namespace backend
