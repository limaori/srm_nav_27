// Copyright 2026 SRM
// SPDX-License-Identifier: Apache-2.0

#ifndef SRM27_MINCO_PIPELINE__LOCALIZATION_GATE_HPP_
#define SRM27_MINCO_PIPELINE__LOCALIZATION_GATE_HPP_

#include <charconv>
#include <cmath>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>

namespace srm27_minco_pipeline
{
// Simulation only; caller serializes clock sampling and access.
// Revocation is latched even if NORMAL arrives before the next tick.
// Only tick() can grant permission to plan; only a locally validated result can grant motion.
class LocalizationGate
{
public:
  enum class ClockPolicy {Realtime, Simulated};
  LocalizationGate() = default;
  explicit LocalizationGate(ClockPolicy policy)
  : reception_age_(policy == ClockPolicy::Simulated ? 0.50 : max_age) {}

  enum class Phase {Hold, Path, Planning, Running};
  struct Decision
  {
    std::uint64_t execution_epoch{1};
    Phase phase{Phase::Hold};
    const char * reason{"initializing"};
    bool canPlan() const {return phase == Phase::Planning || phase == Phase::Running;}
  };

  void observe(std::string_view text, double now, double steady, const std::string & publisher)
  {
    checkTime(now, steady);
    if (cancelled_) {return;}
    if (publisher.empty() || (!publisher_.empty() && publisher_ != publisher)) {
      // A different DDS writer or a rewound simulation requires a new lifecycle session.
      interrupted_ = true;
    }
    if (interrupted_) {return revoke("session_interrupted");}
    publisher_ = publisher;
    Sample sample;
    if (!parse(text, sample)) {return revoke("invalid_state");}
    if (seen_ && (sample.epoch < last_.epoch ||
      (sample.epoch == last_.epoch && (sample.generation < last_.generation ||
      sample.revision < last_.revision))))
    {
      return revoke("old_session");
    }
    if (seen_ && sample.epoch != last_.epoch) {revoke("backend_reset");}
    seen_ = true;
    last_ = sample;
    if (!sample.trusted) {return revoke("untrusted");}
    if (!sample.normal && decision_.phase != Phase::Running) {return revoke("degraded");}
    if (!sample.projected) {return;}  // publishState() is not a TF heartbeat.
    const double stamp = sample.ns * 1e-9;
    if (stamp > now + 1e-6 || now - stamp > max_age || sample.ns < high_water_) {
      return revoke("stale_tf");
    }
    if (sample.ns == high_water_) {return;}
    high_water_ = sample.ns;
    last_tf_ = stamp;
    received_ = steady;
    if (trusted_since_ < 0) {trusted_since_ = stamp;}
  }

  Decision tick(double now, double steady, double odom_stamp, double speed, double path_stamp,
    bool reset = false)
  {
    checkTime(now, steady);
    if (cancelled_ || interrupted_) {return decision_;}
    if (decision_.phase != Phase::Running) {
      if (hold_start_ < 0) {hold_start_ = now;}
      if (now - hold_start_ > 30.0) {
        cancelled_ = true;
        revoke("recovery_timeout");
        return decision_;
      }
    }
    if (reset || !std::isfinite(speed) || speed < 0 || !std::isfinite(odom_stamp) ||
      odom_stamp <= 0 || odom_stamp > now + 1e-6 || now - odom_stamp > max_age ||
      odom_stamp < last_odom_)
    {
      revoke("odom_invalid");
      return decision_;
    }
    if (last_tf_ < 0 || interrupted_) {return decision_;}
    if (decision_.phase != Phase::Running) {
      if (speed > 0.03) {
        stopped_since_ = -1;
        if (decision_.phase != Phase::Hold) {revoke("not_stopped");}
      } else if (stopped_since_ < 0 || odom_stamp - last_odom_ > max_age) {
        stopped_since_ = odom_stamp;
      }
      if (decision_.phase == Phase::Hold && last_tf_ - trusted_since_ >= 0.3 &&
        stopped_since_ >= 0 && odom_stamp - stopped_since_ >= 0.1)
      {
        decision_.phase = Phase::Path;
        decision_.reason = "await_new_path";
        after_ = now;
      }
      if (decision_.phase == Phase::Path && path_stamp > after_ && path_stamp <= now) {
        decision_.phase = Phase::Planning;
        decision_.reason = "await_validated_trajectory";
      }
    }
    last_odom_ = odom_stamp;
    if (decision_.canPlan() && !(path_stamp > after_ && path_stamp <= now)) {
      revoke("old_path");
    }
    return decision_;
  }

  // Monitor across FollowPath sessions. After revocation, require two new TF samples
  // before reprojection of the retained route and permit() before resuming MPC.
  Decision tickForReplan(double now, double steady, bool odom_reset)
  {
    checkTime(now, steady);
    if (cancelled_ || interrupted_) {
      return decision_;
    }
    if (odom_reset) {
      revoke("odom_invalid");
    } else if (
      decision_.phase == Phase::Hold && last_tf_ > trusted_since_ && trusted_since_ >= 0 &&
      last_.normal)
    {
      // On initial acquisition no old trajectory exists. Ordinary start-up escape
      // remains available, just as on later goals with continuous localization.
      const bool initial = decision_.execution_epoch == Decision{}.execution_epoch;
      decision_.phase = initial ? Phase::Running : Phase::Planning;
      decision_.reason = initial ? "running" : "await_validated_trajectory";
    }
    return decision_;
  }

  // Re-check on return from the asynchronous solver and immediately before command output.
  bool permit(std::uint64_t epoch, double now, double steady, bool validated)
  {
    checkTime(now, steady);
    if (decision_.execution_epoch != epoch || !decision_.canPlan()) {return false;}
    if (validated) {
      hold_start_ = -1;
      decision_.phase = Phase::Running;
      decision_.reason = "running";
    }
    return decision_.phase == Phase::Running;
  }

  Decision current(double now, double steady)
  {
    checkTime(now, steady);
    return decision_;
  }

  void invalidateTransform() {revoke("invalid_map_transform");}

  void cancel()
  {
    cancelled_ = true;
    revoke("cancelled");
  }

  void beginGoal()
  {
    cancelled_ = false;
    hold_start_ = -1;
    revoke("new_goal");
  }

private:
  struct Sample
  {
    std::uint64_t epoch{}, generation{}, revision{}, ns{};
    bool projected{}, normal{}, trusted{};
  };

  static bool parse(std::string_view text, Sample & s)
  {
    std::map<std::string_view, std::string_view> fields;
    while (!text.empty()) {
      const auto end = text.find(';');
      const auto field = text.substr(0, end);
      const auto sep = field.find('=');
      if (sep == 0 || sep == field.npos ||
        !fields.emplace(field.substr(0, sep), field.substr(sep + 1)).second) {return false;}
      if (end == text.npos) {break;}
      text.remove_prefix(end + 1);
    }
    const auto read = [&](const char * key, std::uint64_t & out) {
      const auto value = fields[key];
      if (value.empty()) {return false;}
      const auto end = value.data() + value.size();
      const auto result = std::from_chars(value.data(), end, out);
      return result.ec == std::errc{} && result.ptr == end;
    };
    s.normal = fields["status"] == "NORMAL";
    s.trusted = (s.normal || fields["status"] == "OBS_DEGRADED") &&
      fields["pose_trusted"] == "true" && fields["tf_frozen"] == "false";
    s.projected = fields["tf_published"] == "true";
    return read("epoch", s.epoch) && read("generation", s.generation) &&
      read("pose_revision", s.revision) && read("stamp_ns", s.ns) &&
      (s.projected ? s.ns > 0 : fields["tf_published"] == "false" && s.ns == 0);
  }

  void checkTime(double now, double steady)
  {
    if (!std::isfinite(now) || !std::isfinite(steady) || now + 1e-6 < now_ || steady < steady_) {
      interrupted_ = true;
    }
    now_ = now;
    steady_ = steady;
    if (interrupted_) {return revoke("session_interrupted");}
    // At 0.15x simulation speed a fresh 20 Hz projection arrives every 333 ms.
    // Keep the 250 ms sample-age limit and a separate stalled-clock watchdog.
    if (last_tf_ >= 0 && (now - last_tf_ > max_age || steady - received_ > reception_age_)) {
      revoke("projection_timeout");
    }
  }

  void revoke(const char * reason)
  {
    if (decision_.phase != Phase::Hold) {++decision_.execution_epoch;}
    decision_.phase = Phase::Hold;
    decision_.reason = reason;
    last_tf_ = trusted_since_ = stopped_since_ = last_odom_ = -1;
  }

  static constexpr double max_age = 0.25;  // provisional offline thresholds, seconds
  double reception_age_{max_age};
  Decision decision_;
  Sample last_;
  std::string publisher_;
  std::uint64_t high_water_{0};
  bool seen_{false}, interrupted_{false}, cancelled_{false};
  double hold_start_{-1};
  double now_{-1}, steady_{-1}, last_tf_{-1}, received_{-1}, trusted_since_{-1};
  double after_{-1}, stopped_since_{-1}, last_odom_{-1};
};
}  // namespace srm27_minco_pipeline
#endif  // SRM27_MINCO_PIPELINE__LOCALIZATION_GATE_HPP_
