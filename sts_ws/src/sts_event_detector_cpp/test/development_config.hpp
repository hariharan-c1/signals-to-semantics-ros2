// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef DEVELOPMENT_CONFIG_HPP_
#define DEVELOPMENT_CONFIG_HPP_

#include "sts_event_detector_cpp/braking_detector.hpp"

namespace sts_event_detector_cpp
{

// M2.3A synthetic probes. This header belongs only to test targets.
constexpr DetectorConfig kDevelopment{
  0.15, -1.3355918960530604, -6.227569436108014, 0.8,
  100000000, 100000000, 250000000, 200000000, 250000000, 200000000, 0.10};

}  // namespace sts_event_detector_cpp

#endif  // DEVELOPMENT_CONFIG_HPP_
