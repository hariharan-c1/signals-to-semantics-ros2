// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef DEVELOPMENT_CONFIG_HPP_
#define DEVELOPMENT_CONFIG_HPP_

#include "sts_event_detector_cpp/braking_detector.hpp"
#include "sts_window_manager_cpp/window_manager.hpp"

namespace sts_window_manager_cpp
{

constexpr int64_t kMs = 1000000;

// Approved M2.4A development bounds. This header belongs only to test targets.
constexpr WindowConfig kDevelopment{
  2000 * kMs, 2000 * kMs, 30000 * kMs, 250 * kMs, 4096, 4096, 16};

// Same synthetic probes as sts_event_detector_cpp/config/development.yaml.
constexpr sts_event_detector_cpp::DetectorConfig kDetector{
  0.15, -1.3355918960530604, -6.227569436108014, 0.8,
  100 * kMs, 100 * kMs, 250 * kMs, 200 * kMs, 250 * kMs, 200 * kMs, 0.10};

inline Trigger to_trigger(const sts_event_detector_cpp::Candidate & candidate)
{
  return {candidate.id, candidate.start.stamp_ns, candidate.end.stamp_ns, candidate.confirmed_ns};
}

}  // namespace sts_window_manager_cpp

#endif  // DEVELOPMENT_CONFIG_HPP_
