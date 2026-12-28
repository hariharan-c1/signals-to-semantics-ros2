// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "sts_event_detector_cpp/braking_detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace sts_event_detector_cpp
{
namespace
{

// Inputs are ordered. Unsigned subtraction also covers INT64_MIN to INT64_MAX.
uint64_t elapsed(int64_t later, int64_t earlier)
{
  return static_cast<uint64_t>(later) - static_cast<uint64_t>(earlier);
}

}  // namespace

BrakingDetector::BrakingDetector(const DetectorConfig & config)
: config_(config)
{
  if (!std::isfinite(config.ema_time_constant_s) || config.ema_time_constant_s <= 0 ||
    !std::isfinite(config.acceleration_limit_mps2) || config.acceleration_limit_mps2 >= 0 ||
    !std::isfinite(config.jerk_limit_mps3) || config.jerk_limit_mps3 >= 0 ||
    !std::isfinite(config.drop_threshold_mps) || config.drop_threshold_mps < 0 ||
    config.hint_ns < 0 || config.sustain_ns <= 0 || config.min_duration_ns <= 0 ||
    config.merge_ns <= 0 || config.max_gap_ns <= 0 || config.evidence_window_ns <= 0 ||
    config.evidence_window_ns > config.merge_ns ||
    !std::isfinite(config.standstill_tolerance_mps) || config.standstill_tolerance_mps < 0)
  {
    throw std::invalid_argument("Invalid braking detector probes or evidence window");
  }
}

void BrakingDetector::Extrema::include(const Signal & sample)
{
  acceleration = std::min(acceleration, *sample.acceleration_mps2);
  if (sample.jerk_mps3 && (!jerk || *sample.jerk_mps3 < *jerk)) {
    jerk = sample.jerk_mps3;
  }
}

void BrakingDetector::remember(const Signal & sample)
{
  // At the next strictly later stamp, observations this old cannot contribute
  // to a new onset. Pending closure reads the queue before this eviction.
  while (!history_.empty() &&
    elapsed(sample.stamp_ns, history_.front().stamp_ns) >=
    static_cast<uint64_t>(config_.merge_ns))
  {
    history_.pop_front();
  }
  if (history_.size() == kCapacity) {
    last_lost_ns_ = history_.front().stamp_ns;
    history_.pop_front();
    ++telemetry_.capacity_losses;
  }
  history_.push_back({sample.stamp_ns, sample.velocity_mps});
  telemetry_.peak_buffered = std::max(telemetry_.peak_buffered, history_.size());
}

std::optional<double> BrakingDetector::median(int64_t boundary_ns, bool before) const
{
  const auto width = static_cast<uint64_t>(config_.evidence_window_ns);
  if (last_lost_ns_) {
    const bool incomplete = before ?
      elapsed(boundary_ns, *last_lost_ns_) <= width : *last_lost_ns_ > boundary_ns;
    if (incomplete) {
      return std::nullopt;
    }
  }

  std::array<double, kCapacity> values;
  size_t count = 0;
  for (const auto & reading : history_) {
    if (before ? reading.stamp_ns >= boundary_ns : reading.stamp_ns <= boundary_ns) {
      continue;
    }
    const auto distance = before ?
      elapsed(boundary_ns, reading.stamp_ns) : elapsed(reading.stamp_ns, boundary_ns);
    if (distance <= width) {
      values[count++] = reading.velocity_mps;
    }
  }
  if (count == 0) {
    return std::nullopt;
  }
  std::sort(values.begin(), values.begin() + count);
  const size_t middle = count / 2;
  if (count % 2 == 1) {
    return values[middle];
  }
  const double low = values[middle - 1];
  const double high = values[middle];
  // Opposite signs bound the sum. Like signs bound the difference.
  if (low < 0 && high > 0) {
    return (low + high) / 2;
  }
  return low + (high - low) / 2;
}

void BrakingDetector::begin(const Signal & sample)
{
  start_ = sample;
  pre_median_ = median(sample.stamp_ns, true);
  extrema_ = {*sample.acceleration_mps2, sample.jerk_mps3};
}

void BrakingDetector::advance(const Signal & sample)
{
  const bool braking = *sample.acceleration_mps2 <= config_.acceleration_limit_mps2;
  if (phase_ == Phase::Running || phase_ == Phase::Pending) {
    // Keep pause extrema in case of resumption, but freeze the first end
    // so that a later confirmation cannot include post-event derivatives.
    extrema_.include(sample);
    if (braking) {
      phase_ = Phase::Running;
    } else if (phase_ == Phase::Running) {
      end_ = sample;
      at_end_ = extrema_;
      phase_ = Phase::Pending;
    }
    return;
  }

  if (phase_ == Phase::Hint &&
    elapsed(sample.stamp_ns, start_.stamp_ns) > static_cast<uint64_t>(config_.hint_ns))
  {
    phase_ = Phase::Idle;
  }
  if (braking) {
    if (phase_ == Phase::Idle) {
      begin(sample);
    } else {
      extrema_.include(sample);
    }
    const auto sustain = static_cast<uint64_t>(config_.sustain_ns);
    if (phase_ != Phase::Tentative) {
      first_acceleration_ns_ = sample.stamp_ns;
      phase_ = Phase::Tentative;
    } else if (elapsed(sample.stamp_ns, first_acceleration_ns_) >= sustain) {
      phase_ = Phase::Running;
    }
    return;
  }

  if (phase_ == Phase::Tentative) {
    phase_ = Phase::Idle;
  }
  if (sample.jerk_mps3 && *sample.jerk_mps3 <= config_.jerk_limit_mps3) {
    begin(sample);
    phase_ = Phase::Hint;
  } else if (phase_ == Phase::Hint) {
    extrema_.include(sample);
  }
}

std::optional<Candidate> BrakingDetector::close(int64_t confirmed_ns)
{
  phase_ = Phase::Idle;
  if (elapsed(end_.stamp_ns, start_.stamp_ns) < static_cast<uint64_t>(config_.min_duration_ns)) {
    ++telemetry_.too_short;
    return std::nullopt;
  }
  const auto post = median(end_.stamp_ns, false);
  std::optional<double> drop;
  Evidence evidence = Evidence::Unavailable;
  if (pre_median_ && post) {
    const double measured = *pre_median_ - *post;
    if (std::isfinite(measured)) {
      drop = measured;
      evidence = measured >= config_.drop_threshold_mps ? Evidence::AtOrAbove : Evidence::Below;
    } else {
      ++telemetry_.arithmetic_errors;
    }
  }
  return Candidate{
    ++telemetry_.emitted, start_, end_, confirmed_ns, at_end_.acceleration, at_end_.jerk,
    pre_median_, post, drop, evidence};
}

std::optional<Candidate> BrakingDetector::update(
  int64_t stamp_ns, std::optional<double> velocity_mps)
{
  if (!velocity_mps || !std::isfinite(*velocity_mps) ||
    *velocity_mps < -config_.standstill_tolerance_mps)
  {
    ++telemetry_.invalid_velocity;
    return std::nullopt;
  }
  if (latest_ && stamp_ns <= latest_->stamp_ns) {
    ++telemetry_.non_increasing;
    return std::nullopt;
  }

  Signal sample{stamp_ns, *velocity_mps, *velocity_mps, std::nullopt, std::nullopt};
  std::optional<Candidate> candidate;
  if (latest_ && elapsed(stamp_ns, latest_->stamp_ns) > static_cast<uint64_t>(config_.max_gap_ns)) {
    ++telemetry_.gaps;
    if (phase_ == Phase::Pending) {
      candidate = close(stamp_ns);
    } else if (phase_ == Phase::Running) {
      ++telemetry_.discarded_active;
    }
    phase_ = Phase::Idle;
    history_.clear();
    last_lost_ns_.reset();
  } else if (latest_) {
    const double dt = static_cast<double>(elapsed(stamp_ns, latest_->stamp_ns)) / 1e9;
    const double alpha = -std::expm1(-dt / config_.ema_time_constant_s);
    sample.ema_mps = latest_->ema_mps + alpha * (*velocity_mps - latest_->ema_mps);
    sample.acceleration_mps2 = (sample.ema_mps - latest_->ema_mps) / dt;
    if (latest_->acceleration_mps2) {
      sample.jerk_mps3 = (*sample.acceleration_mps2 - *latest_->acceleration_mps2) / dt;
    }
    if (!std::isfinite(*sample.acceleration_mps2) ||
      (sample.jerk_mps3 && !std::isfinite(*sample.jerk_mps3)))
    {
      ++telemetry_.arithmetic_errors;
      return std::nullopt;
    }

    if (phase_ == Phase::Pending &&
      elapsed(stamp_ns, end_.stamp_ns) > static_cast<uint64_t>(config_.merge_ns))
    {
      candidate = close(stamp_ns);
    }
    advance(sample);
  }
  latest_ = sample;
  remember(sample);
  ++telemetry_.accepted;
  return candidate;
}

}  // namespace sts_event_detector_cpp
