// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>

#include "development_config.hpp"

namespace
{

using sts_event_detector_cpp::BrakingDetector;
using sts_event_detector_cpp::Candidate;
using sts_event_detector_cpp::DetectorConfig;
using sts_event_detector_cpp::Evidence;
using sts_event_detector_cpp::kDevelopment;

void write_optional(std::optional<double> value)
{
  if (value) {
    std::cout << ' ' << *value;
  } else {
    std::cout << " NA";
  }
}

void write_candidate(int drive, const Candidate & event)
{
  std::cout << drive << ' ' << event.id << ' ' << event.start.stamp_ns << ' ' <<
    event.end.stamp_ns << ' ' << event.confirmed_ns << ' ' << event.start.velocity_mps <<
    ' ' << event.end.velocity_mps << ' ' << event.start.ema_mps << ' ' << event.end.ema_mps <<
    ' ' << event.min_acceleration_mps2;
  write_optional(event.min_jerk_mps3);
  write_optional(event.pre_median_mps);
  write_optional(event.post_median_mps);
  write_optional(event.drop_mps);
  switch (event.evidence) {
    case Evidence::AtOrAbove:
      std::cout << " pass\n";
      break;
    case Evidence::Below:
      std::cout << " below\n";
      break;
    case Evidence::Unavailable:
      std::cout << " unavailable\n";
      break;
  }
}

int benchmark()
{
  BrakingDetector detector(kDevelopment);
  constexpr int64_t count = 1000000;
  // Repeat a four-second profile at 500 Hz with one braking episode per cycle.
  const auto start = std::chrono::steady_clock::now();
  for (int64_t i = 0; i < count; ++i) {
    const int64_t phase = i % 2000;
    const auto braking_steps = std::clamp<int64_t>(phase - 500, 0, 500);
    detector.update(i * 2000000, 18.0 - 0.006 * braking_steps);
  }
  const auto duration = std::chrono::steady_clock::now() - start;
  const auto ns = std::chrono::duration<double, std::nano>(duration).count();
  const auto & stats = detector.telemetry();
  std::cout << stats.accepted << " samples, " << stats.emitted << " candidates, " <<
    ns / count << " ns/update, peak " << stats.peak_buffered << " samples, " <<
    stats.capacity_losses << " capacity losses\n";
  return stats.accepted == count && stats.emitted == 500 && stats.capacity_losses == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--benchmark") {
    return benchmark();
  }
  DetectorConfig config = kDevelopment;
  const bool trial = argc == 3 && std::string(argv[1]) == "--trial-tolerance";
  if (trial) {
    config.standstill_tolerance_mps = std::stod(argv[2]);
    if (!std::isfinite(config.standstill_tolerance_mps) || config.standstill_tolerance_mps < 0) {
      return 2;
    }
  }
  const bool report_telemetry = argc == 13 && std::string(argv[1]) == "--oracle-config";
  if (report_telemetry) {
    config = {
      std::stod(argv[2]), std::stod(argv[3]), std::stod(argv[4]), std::stod(argv[5]),
      std::stoll(argv[6]), std::stoll(argv[7]), std::stoll(argv[8]), std::stoll(argv[9]),
      std::stoll(argv[10]), std::stoll(argv[11]), std::stod(argv[12])};
  } else if (argc != 1 && !trial) {
    return 2;
  }
  std::cout << std::setprecision(17);
  int drive;
  size_t count;
  while (std::cin >> drive >> count) {
    BrakingDetector detector(config);
    for (size_t i = 0; i < count; ++i) {
      int64_t stamp;
      double velocity;
      if (!(std::cin >> stamp >> velocity)) {
        return 2;
      }
      const auto event = detector.update(stamp, velocity);
      if (event) {
        write_candidate(drive, *event);
      }
    }
    const auto & stats = detector.telemetry();
    if (report_telemetry) {
      std::cerr << stats.accepted << ' ' << stats.gaps << ' ' << stats.discarded_active << ' ' <<
        stats.capacity_losses << ' ' << stats.peak_buffered << ' ' << stats.emitted << '\n';
    }
    if (trial) {
      std::cerr << drive << ' ' << stats.accepted << ' ' << stats.invalid_velocity << ' ' <<
        stats.emitted << ' ' << stats.gaps << ' ' << stats.discarded_active << ' ' <<
        stats.too_short << '\n';
    }
    const auto expected = trial ? count - stats.invalid_velocity : count;
    if (stats.accepted != expected || (!report_telemetry && stats.capacity_losses != 0)) {
      return 1;
    }
  }
  return std::cin.eof() ? 0 : 2;
}
