// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef STS_EVENT_DETECTOR_CPP__BRAKING_DETECTOR_HPP_
#define STS_EVENT_DETECTOR_CPP__BRAKING_DETECTOR_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>

namespace sts_event_detector_cpp
{

struct DetectorConfig
{
  // Invalid sentinels keep every probe mandatory.
  double ema_time_constant_s = 0;
  double acceleration_limit_mps2 = 0;
  double jerk_limit_mps3 = 0;
  double drop_threshold_mps = -1;
  int64_t hint_ns = -1;
  int64_t sustain_ns = 0;
  int64_t min_duration_ns = 0;
  int64_t merge_ns = 0;
  int64_t max_gap_ns = 0;
  int64_t evidence_window_ns = 0;
  double standstill_tolerance_mps = -1;
};

struct Signal
{
  int64_t stamp_ns = 0;
  double velocity_mps = 0;
  double ema_mps = 0;
  std::optional<double> acceleration_mps2;
  std::optional<double> jerk_mps3;
};

enum class Evidence {AtOrAbove, Below, Unavailable};

struct Candidate
{
  uint64_t id = 0;
  Signal start{};
  Signal end{};
  int64_t confirmed_ns = 0;
  double min_acceleration_mps2 = 0;
  std::optional<double> min_jerk_mps3;
  std::optional<double> pre_median_mps;
  std::optional<double> post_median_mps;
  std::optional<double> drop_mps;
  Evidence evidence = Evidence::Unavailable;
};

struct Telemetry
{
  uint64_t accepted = 0;
  uint64_t invalid_velocity = 0;
  uint64_t non_increasing = 0;
  uint64_t arithmetic_errors = 0;
  uint64_t gaps = 0;
  uint64_t discarded_active = 0;
  uint64_t too_short = 0;
  uint64_t emitted = 0;
  uint64_t capacity_losses = 0;
  size_t peak_buffered = 0;
};

enum class Phase {Idle, Hint, Tentative, Running, Pending};

class BrakingDetector
{
public:
  static constexpr size_t kCapacity = 256;
  explicit BrakingDetector(const DetectorConfig & config);

  // Signed base_link X measurement. Accept down to -standstill_tolerance_mps inclusive.
  std::optional<Candidate> update(int64_t stamp_ns, std::optional<double> velocity_mps);

  Phase phase() const {return phase_;}
  const Telemetry & telemetry() const {return telemetry_;}
  const std::optional<Signal> & latest() const {return latest_;}
  size_t buffered() const {return history_.size();}

private:
  struct Reading
  {
    int64_t stamp_ns = 0;
    double velocity_mps = 0;
  };

  struct Extrema
  {
    double acceleration = 0;
    std::optional<double> jerk;
    void include(const Signal & sample);
  };

  void remember(const Signal & sample);
  std::optional<double> median(int64_t boundary_ns, bool before) const;
  void begin(const Signal & sample);
  void advance(const Signal & sample);
  std::optional<Candidate> close(int64_t confirmed_ns);

  DetectorConfig config_;
  Telemetry telemetry_;
  std::optional<Signal> latest_;
  std::deque<Reading> history_;
  std::optional<int64_t> last_lost_ns_;

  Phase phase_ = Phase::Idle;
  Signal start_{};
  Signal end_{};
  int64_t first_acceleration_ns_ = 0;
  std::optional<double> pre_median_;
  Extrema extrema_{};
  Extrema at_end_{};
};

}  // namespace sts_event_detector_cpp

#endif  // STS_EVENT_DETECTOR_CPP__BRAKING_DETECTOR_HPP_
