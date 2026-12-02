#pragma once

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>

namespace map_insertion_fence {

enum class Status { Initialized, Normal, Degenerate, Untrusted, Diverged };
enum class Reason { None, InsufficientMatches, MatchTimeout, NonFinite, ExcessiveSpeed, InvalidTimestamp };
enum class Stage { Prior, Prediction, Lio, Vio };

inline const char* name(Status status)
{
  switch (status) {
    case Status::Initialized: return "initialized";
    case Status::Normal: return "normal";
    case Status::Degenerate: return "degenerate";
    case Status::Untrusted: return "untrusted";
    case Status::Diverged: return "diverged";
  }
  return "unknown";
}

inline const char* name(Reason reason)
{
  switch (reason) {
    case Reason::None: return "none";
    case Reason::InsufficientMatches: return "insufficient_plane_matches";
    case Reason::MatchTimeout: return "plane_match_timeout";
    case Reason::NonFinite: return "non_finite_state";
    case Reason::ExcessiveSpeed: return "excessive_speed";
    case Reason::InvalidTimestamp: return "invalid_measurement_timestamp";
  }
  return "unknown";
}

inline const char* name(Stage stage)
{
  switch (stage) {
    case Stage::Prior: return "prior";
    case Stage::Prediction: return "prediction";
    case Stage::Lio: return "LIO";
    case Stage::Vio: return "VIO";
  }
  return "unknown";
}

struct Config {
  bool enabled = false;
  double max_speed_m_s = 0.0;
  double match_timeout_s = 0.5;
  int min_plane_matches = 1;
};

inline bool validTimestamp(double seconds)
{
  return std::isfinite(seconds) && seconds >= 0. && seconds < 9.2e9;
}

template<class State> bool finite(const State& state)
{
  return state.rot_end.allFinite() && state.pos_end.allFinite() && state.vel_end.allFinite() &&
         state.gravity.allFinite() && state.bias_g.allFinite() && state.bias_a.allFinite() &&
         state.cov.allFinite() && std::isfinite(state.inv_expo_time);
}

class Fence {
public:
  explicit Fence(Config config = {}) : config_(config)
  {
    if (config_.enabled && (!std::isfinite(config_.max_speed_m_s) || config_.max_speed_m_s <= 0 ||
        !std::isfinite(config_.match_timeout_s) || config_.match_timeout_s <= 0 || config_.min_plane_matches <= 0))
      throw std::invalid_argument("map_insertion_fence requires finite positive speed, timeout and support thresholds");
  }

  bool enabled() const { return config_.enabled; }
  Status status() const { return status_; }
  Reason reason() const { return reason_; }
  bool latched() const { return status_ == Status::Untrusted || status_ == Status::Diverged; }
  Stage failureStage() const { return failure_stage_; }
  double firstTrustLossTime() const { return trust_loss_s_; }
  bool canWriteVisual() const { return !enabled() || status_ == Status::Normal; }

  bool checkMotion(double stamp, Stage stage, bool finite_state, double speed)
  {
    if (!enabled()) return true;
    if (latched()) return false;
    if (!validTimestamp(stamp))
      return latch(Status::Untrusted, Reason::InvalidTimestamp, stamp, stage);
    if (!finite_state || !std::isfinite(speed))
      return latch(Status::Diverged, Reason::NonFinite, stamp, stage);
    if (speed > config_.max_speed_m_s)
      return latch(Status::Diverged, Reason::ExcessiveSpeed, stamp, stage);
    return true;
  }

  bool acceptLio(double stamp, std::size_t matches)
  {
    if (!enabled()) return true;
    if (latched()) return false;
    if (!validTimestamp(stamp) || stamp <= last_lio_s_)
      return latch(Status::Untrusted, Reason::InvalidTimestamp, stamp, Stage::Lio);
    last_lio_s_ = stamp;
    if (matches >= static_cast<std::size_t>(config_.min_plane_matches)) {
      missing_since_s_ = -1.;
      status_ = Status::Normal;
      reason_ = Reason::None;
      return true;
    }
    if (missing_since_s_ < 0.) missing_since_s_ = stamp;
    if (stamp >= missing_since_s_ + config_.match_timeout_s)
      return latch(Status::Untrusted, Reason::MatchTimeout, stamp, Stage::Lio);
    status_ = Status::Degenerate;
    reason_ = Reason::InsufficientMatches;
    return false;
  }

private:
  bool latch(Status status, Reason reason, double stamp, Stage stage)
  {
    status_ = status;
    reason_ = reason;
    trust_loss_s_ = stamp;
    failure_stage_ = stage;
    return false;
  }

  Config config_;
  Status status_ = Status::Initialized;
  Reason reason_ = Reason::None;
  Stage failure_stage_ = Stage::Prior;
  double last_lio_s_ = -1.;
  double missing_since_s_ = -1.;
  double trust_loss_s_ = std::numeric_limits<double>::quiet_NaN();
};

}  // namespace map_insertion_fence
