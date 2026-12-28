// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

#include "development_config.hpp"
#include "sts_ego_state_cpp/ego_kinematics_estimator.hpp"

namespace
{

using sts_event_detector_cpp::BrakingDetector;
using sts_window_manager_cpp::Closure;
using sts_window_manager_cpp::EgoSample;
using sts_window_manager_cpp::kDetector;
using sts_window_manager_cpp::kDevelopment;
using sts_window_manager_cpp::Trigger;
using sts_window_manager_cpp::Window;
using sts_window_manager_cpp::WindowConfig;
using sts_window_manager_cpp::WindowManager;

void write_optional(std::optional<double> value)
{
  if (value) {
    std::cout << ' ' << *value;
  } else {
    std::cout << " NA";
  }
}

// Tokens also carry nan and inf, which stream extraction does not accept.
std::optional<double> read_optional()
{
  std::string token;
  std::cin >> token;
  return token.empty() || token == "NA" ? std::nullopt : std::optional<double>(std::stod(token));
}

void write_windows(int64_t index, size_t call, const std::vector<Window> & windows)
{
  for (const auto & window : windows) {
    const char * reason = window.closure == Closure::Ready ? "Ready" :
      window.closure == Closure::CapacityLimit ? "CapacityLimit" : "EndOfInput";
    std::cout << "W " << index << ' ' << call << ' ' << window.trigger.id << ' ' << reason << ' ' <<
      window.requested_start_ns << ' ' << window.requested_end_ns << ' ' << window.decision_ns <<
      ' ' << window.start_covered << ' ' << window.end_covered << ' ' << window.gap_observed <<
      ' ' << window.truncated << ' ' << window.complete;
    for (const auto & sample : window.samples) {
      std::cout << ' ' << sample.stamp_ns << ' ' << sample.velocity_mps;
      write_optional(sample.acceleration_mps2);
      write_optional(sample.jerk_mps3);
    }
    std::cout << '\n';
  }
}

// Replay the upstream estimator separately, since the two subscribers can lose
// different observations. Keep invalid derivatives distinct from real zeros.
int ego_trace()
{
  sts_ego_state_cpp::EgoKinematicsEstimator estimator(0.25);
  int64_t stamp;
  double velocity;
  std::cout << std::setprecision(17);
  while (std::cin >> stamp >> velocity) {
    const auto result = estimator.update(stamp, velocity);
    if (!result.sample) {
      return 1;
    }
    std::cout << stamp << ' ' << result.sample->velocity_mps;
    write_optional(result.sample->acceleration_mps2);
    write_optional(result.sample->jerk_mps3);
    std::cout << '\n';
  }
  return std::cin.eof() ? 0 : 2;
}

int benchmark()
{
  WindowManager manager(kDevelopment);
  constexpr int64_t count = 1000000;
  uint64_t events = 0;
  uint64_t windows = 0;
  uint64_t complete = 0;
  double worst_us = 0;
  // 100 Hz stream with a one-second event every five seconds of source time.
  const auto start = std::chrono::steady_clock::now();
  for (int64_t i = 0; i < count; ++i) {
    const auto before = std::chrono::steady_clock::now();
    auto output = manager.add_sample({i * 10000000, 10, 0.5, 0.1});
    if (i % 500 == 400) {
      const int64_t now = i * 10000000;
      auto more = manager.add_event(
        {++events, now - 1250000000, now - 250000000, now});
      output.insert(output.end(), more.begin(), more.end());
    }
    const auto spent = std::chrono::steady_clock::now() - before;
    worst_us = std::max(worst_us, std::chrono::duration<double, std::micro>(spent).count());
    windows += output.size();
    complete += std::count_if(
      output.begin(), output.end(), [](const Window & window) {return window.complete;});
  }
  const auto spent = std::chrono::steady_clock::now() - start;
  std::cout << count << " samples, " << events << " events, " << windows << " windows, " <<
    complete << " complete, " << std::chrono::duration<double, std::nano>(spent).count() / count <<
    " ns/sample including timer, worst " << worst_us << " us, peak history " <<
    manager.telemetry().peak_history << ", " << sizeof(EgoSample) << " bytes/sample\n";
  return windows + manager.pending() == events && complete == windows ? 0 : 1;
}

}  // namespace

// Commands: s stamp v a j | d stamp v (also drives the detector) | e id start end confirmed | f
int main(int argc, char ** argv)
{
  if (argc == 2 && std::string(argv[1]) == "--benchmark") {
    return benchmark();
  }
  if (argc == 2 && std::string(argv[1]) == "--ego") {
    return ego_trace();
  }
  if (argc != 1) {
    return 2;
  }
  std::cout << std::setprecision(17);
  int64_t index;
  size_t count;
  WindowConfig config;
  while (std::cin >> index >> config.pre_context_ns >> config.post_context_ns >>
    config.retention_ns >> config.max_gap_ns >> config.max_history >>
    config.max_window_samples >> config.max_pending >> count)
  {
    WindowManager manager(config);
    BrakingDetector detector(kDetector);
    for (size_t i = 0; i < count; ++i) {
      char command = 0;
      std::cin >> command;
      if (command == 's') {
        EgoSample sample;
        std::cin >> sample.stamp_ns;
        sample.velocity_mps = read_optional().value_or(0);
        sample.acceleration_mps2 = read_optional();
        sample.jerk_mps3 = read_optional();
        write_windows(index, i, manager.add_sample(sample));
      } else if (command == 'd') {
        EgoSample sample;
        std::cin >> sample.stamp_ns >> sample.velocity_mps;
        write_windows(index, i, manager.add_sample(sample));
        if (const auto event = detector.update(sample.stamp_ns, sample.velocity_mps)) {
          write_windows(index, i, manager.add_event(sts_window_manager_cpp::to_trigger(*event)));
        }
      } else if (command == 'e') {
        Trigger trigger;
        std::cin >> trigger.id >> trigger.start_ns >> trigger.end_ns >> trigger.confirmed_ns;
        write_windows(index, i, manager.add_event(trigger));
      } else if (command == 'f') {
        write_windows(index, i, manager.finish());
      } else {
        return 2;
      }
      if (!std::cin) {
        return 2;
      }
    }
    const auto & t = manager.telemetry();
    std::cout << "T " << index;
    for (uint64_t value : {t.accepted_samples, t.invalid_samples, t.non_increasing_samples,
        t.gaps, t.history_capacity_losses, t.truncated_samples, t.accepted_events,
        t.invalid_events, t.stale_events, t.skipped_event_ids, t.samples_after_finish,
        t.events_after_finish, t.ready, t.capacity_limited, t.ended,
        static_cast<uint64_t>(t.peak_history), static_cast<uint64_t>(t.peak_pending),
        t.detector_restarts})
    {
      std::cout << ' ' << value;
    }
    std::cout << '\n';
  }
  return std::cin.eof() ? 0 : 2;
}
