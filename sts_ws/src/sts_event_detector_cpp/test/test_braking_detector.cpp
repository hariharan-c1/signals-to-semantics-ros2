// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>

#include "gtest/gtest.h"
#include "development_config.hpp"

namespace sts_event_detector_cpp
{
namespace
{

constexpr int64_t kMs = 1000000;
constexpr double kTolerance = 1e-9;

// Isolate state-machine boundaries with an effectively unit EMA weight.
DetectorConfig boundary_config()
{
  auto config = kDevelopment;
  config.ema_time_constant_s = 1e-12;
  return config;
}

void pending_run(BrakingDetector & detector, int64_t offset = 0)
{
  EXPECT_FALSE(detector.update(offset, 10));
  EXPECT_FALSE(detector.update(offset + 100 * kMs, 9.5));
  EXPECT_FALSE(detector.update(offset + 200 * kMs, 9));
  EXPECT_EQ(detector.phase(), Phase::Running);
  EXPECT_FALSE(detector.update(offset + 350 * kMs, 9));
  EXPECT_EQ(detector.phase(), Phase::Pending);
}

TEST(BrakingDetector, EmptyAggregatesSupplyNeitherEvidenceNorUsableProbes)
{
  const Candidate empty;
  EXPECT_EQ(empty.id, 0u);
  EXPECT_EQ(empty.evidence, Evidence::Unavailable);
  EXPECT_FALSE(empty.drop_mps);
  EXPECT_FALSE(empty.start.acceleration_mps2);
  EXPECT_FALSE(empty.end.jerk_mps3);
  const DetectorConfig unset;
  EXPECT_THROW(BrakingDetector{unset}, std::invalid_argument);
}

TEST(BrakingDetector, RejectsInvalidConfiguration)
{
  auto config = kDevelopment;
  config.ema_time_constant_s = 0;
  EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
  config = kDevelopment;
  config.jerk_limit_mps3 = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
  config = kDevelopment;
  config.acceleration_limit_mps2 = 1;
  EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
  config = kDevelopment;
  config.drop_threshold_mps = -1;
  EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
  for (auto member : {&DetectorConfig::hint_ns, &DetectorConfig::sustain_ns,
      &DetectorConfig::min_duration_ns, &DetectorConfig::max_gap_ns,
      &DetectorConfig::merge_ns, &DetectorConfig::evidence_window_ns})
  {
    config = kDevelopment;
    config.*member = -1;
    EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
  }
  config = kDevelopment;
  ++config.evidence_window_ns;
  EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
}

TEST(BrakingDetector, StandstillToleranceIsMandatoryFiniteAndNonnegative)
{
  const auto inf = std::numeric_limits<double>::infinity();
  for (const double value : {-1., inf, -inf, std::nan("")}) {
    auto config = kDevelopment;
    config.standstill_tolerance_mps = value;
    EXPECT_THROW(BrakingDetector{config}, std::invalid_argument);
  }
  auto strict = kDevelopment;
  strict.standstill_tolerance_mps = 0;
  BrakingDetector detector(strict);
  detector.update(0, -std::numeric_limits<double>::denorm_min());
  EXPECT_FALSE(detector.latest());
  detector.update(0, 0.);
  EXPECT_EQ(detector.telemetry().accepted, 1u);
  EXPECT_EQ(detector.telemetry().invalid_velocity, 1u);
}

TEST(BrakingDetector, StandstillRejectionPreservesPendingStateAndAllowsRetry)
{
  BrakingDetector detector(boundary_config());
  pending_run(detector);
  const auto buffered = detector.buffered();
  const double below = std::nextafter(-.10, -1.);
  EXPECT_FALSE(detector.update(700 * kMs, below));
  EXPECT_EQ(detector.phase(), Phase::Pending);
  EXPECT_EQ(detector.latest()->stamp_ns, 350 * kMs);
  EXPECT_EQ(detector.buffered(), buffered);
  EXPECT_EQ(detector.telemetry().invalid_velocity, 1u);
  EXPECT_EQ(detector.telemetry().gaps, 0u);
  EXPECT_EQ(detector.telemetry().emitted, 0u);
  const auto event = detector.update(700 * kMs, -.10).value();
  EXPECT_EQ(event.id, 1u);
  EXPECT_EQ(detector.latest()->velocity_mps, -.10);
  EXPECT_EQ(detector.latest()->ema_mps, -.10);
  EXPECT_EQ(detector.telemetry().gaps, 1u);
  EXPECT_FALSE(event.post_median_mps);
}

TEST(BrakingDetector, SignedBoundariesAndEvenMedians)
{
  BrakingDetector detector(boundary_config());
  detector.update(0, 1.);
  detector.update(50 * kMs, 1.);
  detector.update(100 * kMs, .7);
  detector.update(200 * kMs, .3);
  detector.update(300 * kMs, -.08);
  detector.update(350 * kMs, -.10);
  detector.update(400 * kMs, -.10);
  detector.update(450 * kMs, -.10);
  detector.update(500 * kMs, -.06);
  detector.update(550 * kMs, -.04);
  const auto event = detector.update(600 * kMs, -.04).value();
  EXPECT_EQ(event.end.velocity_mps, -.10);
  EXPECT_DOUBLE_EQ(event.end.ema_mps, -.10);
  EXPECT_DOUBLE_EQ(event.post_median_mps.value(), -.08);
  EXPECT_DOUBLE_EQ(event.drop_mps.value(), 1.08);
  EXPECT_EQ(event.evidence, Evidence::AtOrAbove);
}

TEST(BrakingDetector, SignedMedianHandlesOppositeExtremes)
{
  auto config = boundary_config();
  config.standstill_tolerance_mps = std::numeric_limits<double>::max();
  config.ema_time_constant_s = 1e307;
  BrakingDetector detector(config);
  const double limit = std::numeric_limits<double>::max();
  detector.update(0, 0.);
  detector.update(100 * kMs, -limit);
  detector.update(200 * kMs, limit);
  detector.update(250 * kMs, -limit);
  detector.update(350 * kMs, -limit);
  detector.update(500 * kMs, 0.);
  detector.update(600 * kMs, 0.);
  const auto event = detector.update(750 * kMs, 0.).value();
  EXPECT_DOUBLE_EQ(event.pre_median_mps.value(), 0.);
  EXPECT_EQ(event.start.velocity_mps, -limit);
  EXPECT_TRUE(std::isfinite(event.start.ema_mps));
  EXPECT_TRUE(std::isfinite(event.min_acceleration_mps2));
}

TEST(BrakingDetector, OverflowOfSignedDropKeepsCandidateAndAcceptedHistory)
{
  auto config = boundary_config();
  config.standstill_tolerance_mps = 1e308;
  config.merge_ns = 1000 * kMs;
  config.max_gap_ns = 1500 * kMs;
  config.evidence_window_ns = 1000 * kMs;
  BrakingDetector detector(config);
  for (const double velocity : {1e308, 1e308, 5e307, 0., -5e307, -1e308, -1e308, -1e308}) {
    EXPECT_FALSE(detector.update(detector.telemetry().accepted * 1000 * kMs, velocity));
  }
  const auto event = detector.update(8000 * kMs, -1e308).value();
  EXPECT_EQ(event.pre_median_mps, 1e308);
  EXPECT_EQ(event.post_median_mps, -1e308);
  EXPECT_FALSE(event.drop_mps);
  EXPECT_EQ(event.evidence, Evidence::Unavailable);
  EXPECT_EQ(detector.telemetry().accepted, 9u);
  EXPECT_EQ(detector.telemetry().emitted, 1u);
  EXPECT_EQ(detector.telemetry().arithmetic_errors, 1u);
  EXPECT_EQ(detector.latest()->stamp_ns, 8000 * kMs);
  EXPECT_EQ(detector.latest()->velocity_mps, -1e308);
  detector.update(9000 * kMs, -1e308);
  EXPECT_EQ(detector.telemetry().accepted, 10u);
  EXPECT_EQ(detector.telemetry().arithmetic_errors, 1u);
}

TEST(BrakingDetector, FourCleanStopsRetainSignedEvidence)
{
  for (const double rest : {0., -.000001, -.01, -.10}) {
    BrakingDetector detector(kDevelopment);
    std::optional<Candidate> event;
    for (int i = 0; i <= 100; ++i) {
      const double velocity = i >= 70 ? rest : 10. + (rest - 10.) * std::max(i - 20, 0) / 50.;
      if (auto result = detector.update(i * 50 * kMs, velocity)) {
        EXPECT_FALSE(event);
        event = result;
      }
    }
    ASSERT_TRUE(event);
    EXPECT_EQ(detector.telemetry().accepted, 101u);
    EXPECT_EQ(detector.telemetry().emitted, 1u);
    EXPECT_EQ(event->start.stamp_ns, 1050 * kMs);
    EXPECT_EQ(event->end.stamp_ns, 3700 * kMs);
    EXPECT_EQ(event->confirmed_ns, 3950 * kMs);
    EXPECT_EQ(event->end.velocity_mps, rest);
    EXPECT_EQ(event->post_median_mps.value(), rest);
    EXPECT_NEAR(event->drop_mps.value(), 10. - rest, kTolerance);
    EXPECT_LT(event->end.ema_mps, event->start.ema_mps);
  }
}

TEST(BrakingDetector, WarmupAndActualIntervals)
{
  BrakingDetector detector(kDevelopment);
  EXPECT_FALSE(detector.latest());
  detector.update(0, 0);
  ASSERT_TRUE(detector.latest());
  EXPECT_FALSE(detector.latest()->acceleration_mps2);
  EXPECT_FALSE(detector.latest()->jerk_mps3);
  detector.update(35 * kMs, 1);
  const double v1 = 1 - std::exp(-.035 / .15);
  EXPECT_NEAR(detector.latest()->ema_mps, v1, kTolerance);
  EXPECT_NEAR(detector.latest()->acceleration_mps2.value(), v1 / .035, kTolerance);
  EXPECT_FALSE(detector.latest()->jerk_mps3);
  detector.update(100 * kMs, 2);
  const double a2 = (2 - v1) * (1 - std::exp(-.065 / .15)) / .065;
  EXPECT_NEAR(detector.latest()->acceleration_mps2.value(), a2, kTolerance);
  EXPECT_NEAR(detector.latest()->jerk_mps3.value(), (a2 - v1 / .035) / .065, kTolerance);
}

TEST(BrakingDetector, InvalidAndOutOfOrderLeavePendingHistoryIntact)
{
  BrakingDetector detector(boundary_config());
  pending_run(detector);
  const auto size = detector.buffered();
  const double infinity = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(detector.update(900 * kMs, std::nullopt));
  for (double v : {-1., infinity, -infinity, std::nan("")}) {
    EXPECT_FALSE(detector.update(900 * kMs, v));
  }
  EXPECT_FALSE(detector.update(350 * kMs, 0));
  EXPECT_FALSE(detector.update(0, 0));
  EXPECT_EQ(detector.buffered(), size);
  EXPECT_EQ(detector.telemetry().invalid_velocity, 5u);
  EXPECT_EQ(detector.telemetry().non_increasing, 2u);
  EXPECT_EQ(detector.telemetry().accepted, 4u);
  EXPECT_EQ(detector.telemetry().gaps, 0u);
  EXPECT_EQ(detector.latest()->stamp_ns, 350 * kMs);
  EXPECT_EQ(detector.phase(), Phase::Pending);
  detector.update(450 * kMs, 9);
  EXPECT_EQ(detector.update(551 * kMs, 9).value().drop_mps, 1.);
}

TEST(BrakingDetector, ArithmeticRejectionDoesNotPoisonNextSample)
{
  BrakingDetector detector(boundary_config());
  detector.update(0, 10);
  EXPECT_FALSE(detector.update(1, std::numeric_limits<double>::max()));
  EXPECT_EQ(detector.latest()->stamp_ns, 0);
  EXPECT_EQ(detector.telemetry().arithmetic_errors, 1u);
  detector.update(2, 10);
  EXPECT_EQ(detector.latest()->acceleration_mps2, 0.);
  EXPECT_FALSE(detector.latest()->jerk_mps3);
}

TEST(BrakingDetector, GapStrictnessAndSignedTimestampLimits)
{
  BrakingDetector detector(kDevelopment);
  const auto first = std::numeric_limits<int64_t>::min();
  detector.update(first, 1);
  detector.update(first + 250 * kMs, 1);
  EXPECT_EQ(detector.latest()->acceleration_mps2, 0.);
  detector.update(first + 500 * kMs + 1, 2);
  EXPECT_FALSE(detector.latest()->acceleration_mps2);
  const auto last = std::numeric_limits<int64_t>::max();
  detector.update(last - 1, 3);
  EXPECT_EQ(detector.telemetry().gaps, 2u);
  detector.update(last, 3);
  EXPECT_EQ(detector.latest()->acceleration_mps2, 0.);
  EXPECT_FALSE(detector.latest()->jerk_mps3);
}

TEST(BrakingDetector, CleanShortBrakeThroughDevelopmentProbes)
{
  BrakingDetector detector(kDevelopment);
  for (int i = 0; i <= 52; ++i) {
    EXPECT_FALSE(detector.update(i * 50 * kMs, 15 - .15 * std::clamp(i - 40, 0, 6)));
    if (i == 41) {
      EXPECT_EQ(detector.phase(), Phase::Hint);
    } else if (i == 43) {
      EXPECT_EQ(detector.phase(), Phase::Tentative);
    } else if (i == 44) {
      EXPECT_EQ(detector.phase(), Phase::Running);
    }
  }
  EXPECT_EQ(detector.phase(), Phase::Pending);
  const auto event = detector.update(2650 * kMs, 14.1).value();
  EXPECT_EQ(event.start.stamp_ns, 2050 * kMs);
  EXPECT_EQ(event.end.stamp_ns, 2400 * kMs);
  EXPECT_EQ(event.confirmed_ns, 2650 * kMs);
  EXPECT_NEAR(event.start.velocity_mps, 14.85, kTolerance);
  EXPECT_NEAR(event.start.ema_mps, 15 + .15 * std::expm1(-.05 / .15), kTolerance);
  EXPECT_NEAR(event.pre_median_mps.value(), 15, kTolerance);
  EXPECT_NEAR(event.post_median_mps.value(), 14.1, kTolerance);
  EXPECT_NEAR(event.drop_mps.value(), .9, kTolerance);
  EXPECT_EQ(event.evidence, Evidence::AtOrAbove);
}

TEST(BrakingDetector, InclusiveHintAndExpiryOneNanosecondLater)
{
  for (int64_t extra : {0, 1}) {
    BrakingDetector detector(boundary_config());
    detector.update(-100 * kMs, 10);
    detector.update(0, 10);
    detector.update(100 * kMs, 9.9);
    EXPECT_EQ(detector.phase(), Phase::Hint);
    detector.update(200 * kMs + extra, 9.5);
    detector.update(300 * kMs + extra, 9);
    detector.update(500 * kMs, 9);
    const auto event = detector.update(710 * kMs, 9).value();
    EXPECT_EQ(event.start.stamp_ns, extra == 0 ? 100 * kMs : 200 * kMs + 1);
  }
}

TEST(BrakingDetector, BrokenTentativeEntryConsumesEarlierHint)
{
  BrakingDetector detector(boundary_config());
  detector.update(0, 10);
  detector.update(50 * kMs, 10);
  detector.update(100 * kMs, 9.95);
  EXPECT_EQ(detector.phase(), Phase::Hint);
  detector.update(125 * kMs, 9.8);
  detector.update(150 * kMs, 9.8);
  EXPECT_EQ(detector.phase(), Phase::Idle);
  detector.update(175 * kMs, 9.7);
  detector.update(275 * kMs, 9);
  detector.update(425 * kMs, 9);
  EXPECT_EQ(detector.update(650 * kMs, 9).value().start.stamp_ns, 175 * kMs);
}

TEST(BrakingDetector, ExactAccelerationJerkAndSustainThresholds)
{
  auto config = boundary_config();
  config.acceleration_limit_mps2 = -2;
  config.jerk_limit_mps3 = -16;
  BrakingDetector detector(config);
  detector.update(0, 10);
  detector.update(62500000, 10);
  detector.update(125 * kMs, 9.9375);
  EXPECT_EQ(detector.phase(), Phase::Hint);
  detector.update(187500000, 9.8125);
  EXPECT_EQ(detector.phase(), Phase::Tentative);
  detector.update(287499999, 9.5);
  EXPECT_EQ(detector.phase(), Phase::Tentative);
  detector.update(287500000, 9.49);
  EXPECT_EQ(detector.phase(), Phase::Running);
}

TEST(BrakingDetector, DurationBoundaryAndNoPrematureOrForcedClosure)
{
  for (int64_t delta : {-1, 0, 1}) {
    BrakingDetector detector(boundary_config());
    detector.update(0, 10);
    detector.update(100 * kMs, 9.5);
    detector.update(200 * kMs, 9);
    const int64_t end = 350 * kMs + delta;
    EXPECT_FALSE(detector.update(end, 9));
    EXPECT_FALSE(detector.update(end + 200 * kMs, 9));
    EXPECT_EQ(detector.phase(), Phase::Pending);
    EXPECT_EQ(detector.telemetry().emitted, 0u);
    const auto event = detector.update(end + 200 * kMs + 1, 9);
    EXPECT_EQ(event.has_value(), delta >= 0);
    EXPECT_EQ(detector.telemetry().too_short, delta < 0 ? 1u : 0u);
  }
}

TEST(BrakingDetector, MergeEqualityPreservesOnsetAndIncludesPauseExtrema)
{
  BrakingDetector detector(boundary_config());
  pending_run(detector);
  detector.update(450 * kMs, 9.5);
  EXPECT_FALSE(detector.update(550 * kMs, 8.5));
  EXPECT_EQ(detector.phase(), Phase::Running);
  detector.update(650 * kMs, 8.5);
  detector.update(750 * kMs, 10);
  detector.update(800 * kMs, 10);
  const auto event = detector.update(900 * kMs, 10).value();
  EXPECT_EQ(event.start.stamp_ns, 100 * kMs);
  EXPECT_EQ(event.end.stamp_ns, 650 * kMs);
  EXPECT_NEAR(event.min_acceleration_mps2, -10., kTolerance);
  EXPECT_NEAR(event.min_jerk_mps3.value(), -150., kTolerance);
  EXPECT_EQ(event.post_median_mps, 10.);
  EXPECT_EQ(event.drop_mps, 0.);
  EXPECT_EQ(event.evidence, Evidence::Below);
}

TEST(BrakingDetector, FirstSampleBeyondMergeCanStartAnotherRun)
{
  BrakingDetector detector(boundary_config());
  pending_run(detector);
  const auto event = detector.update(550 * kMs + 1, 8).value();
  EXPECT_EQ(event.id, 1u);
  EXPECT_EQ(detector.phase(), Phase::Tentative);
  detector.update(700 * kMs, 7);
  detector.update(850 * kMs, 7);
  EXPECT_EQ(detector.update(1100 * kMs, 7).value().id, 2u);
}

TEST(BrakingDetector, GapDiscardsActiveAndRestartsWarmup)
{
  BrakingDetector detector(boundary_config());
  detector.update(0, 10);
  detector.update(100 * kMs, 9);
  detector.update(200 * kMs, 8);
  EXPECT_EQ(detector.phase(), Phase::Running);
  EXPECT_FALSE(detector.update(450 * kMs + 1, 1));
  EXPECT_EQ(detector.telemetry().discarded_active, 1u);
  EXPECT_EQ(detector.phase(), Phase::Idle);
  EXPECT_EQ(detector.buffered(), 1u);
  EXPECT_FALSE(detector.latest()->acceleration_mps2);
  EXPECT_FALSE(detector.latest()->jerk_mps3);
}

TEST(BrakingDetector, GapClosureUsesOnlyPreGapEvidenceAndPreservesIds)
{
  BrakingDetector detector(boundary_config());
  pending_run(detector);
  const auto first = detector.update(700 * kMs, 0).value();
  EXPECT_EQ(first.id, 1u);
  EXPECT_EQ(first.confirmed_ns, 700 * kMs);
  EXPECT_FALSE(first.post_median_mps);
  EXPECT_FALSE(first.drop_mps);
  EXPECT_EQ(first.evidence, Evidence::Unavailable);
  pending_run(detector, 1100 * kMs);
  detector.update(1500 * kMs, 9);
  const auto second = detector.update(1800 * kMs, 0).value();
  EXPECT_EQ(second.id, 2u);
  EXPECT_EQ(second.post_median_mps, 9.);
  EXPECT_EQ(second.evidence, Evidence::AtOrAbove);
  EXPECT_EQ(detector.telemetry().gaps, 3u);
  EXPECT_EQ(detector.telemetry().emitted, 2u);
}

TEST(BrakingDetector, WindowEdgesEvenMediansAndPostEventExtrema)
{
  BrakingDetector detector(boundary_config());
  detector.update(-101 * kMs, 8);
  detector.update(-100 * kMs, 8);
  pending_run(detector);
  detector.update(400 * kMs, 10);
  detector.update(550 * kMs, 10);
  const auto event = detector.update(551 * kMs, 20).value();
  EXPECT_EQ(event.pre_median_mps, 9.);
  EXPECT_EQ(event.post_median_mps, 10.);
  EXPECT_EQ(event.drop_mps, -1.);
  EXPECT_NEAR(event.min_acceleration_mps2, -5, kTolerance);
}

TEST(BrakingDetector, EvidenceThresholdIsInclusive)
{
  for (const double cutoff : {1., std::nextafter(1., 2.)}) {
    auto config = boundary_config();
    config.drop_threshold_mps = cutoff;
    BrakingDetector detector(config);
    pending_run(detector);
    detector.update(400 * kMs, 9);
    const auto event = detector.update(600 * kMs, 9).value();
    EXPECT_EQ(event.drop_mps, 1.);
    EXPECT_EQ(event.evidence, cutoff == 1. ? Evidence::AtOrAbove : Evidence::Below);
  }
}

TEST(BrakingDetector, MissingPreHistoryIsExplicit)
{
  BrakingDetector detector(boundary_config());
  detector.update(0, 10);
  detector.update(250 * kMs, 9);
  detector.update(350 * kMs, 8);
  detector.update(500 * kMs, 8);
  detector.update(600 * kMs, 8);
  const auto event = detector.update(750 * kMs, 8).value();
  EXPECT_FALSE(event.pre_median_mps);
  EXPECT_EQ(event.post_median_mps, 8.);
  EXPECT_FALSE(event.drop_mps);
  EXPECT_EQ(event.evidence, Evidence::Unavailable);
}

TEST(BrakingDetector, CapacityLossInvalidatesOnlyAffectedWindowsThenRecovers)
{
  BrakingDetector detector(boundary_config());
  for (int i = 0; i < 300; ++i) {
    detector.update(i, 10);
  }
  EXPECT_EQ(detector.telemetry().capacity_losses, 44u);
  EXPECT_EQ(detector.buffered(), BrakingDetector::kCapacity);
  detector.update(100 * kMs, 9.5);
  detector.update(200 * kMs, 9);
  detector.update(350 * kMs, 9);
  detector.update(450 * kMs, 9);
  const auto first = detector.update(600 * kMs, 9).value();
  EXPECT_FALSE(first.pre_median_mps);
  EXPECT_EQ(first.post_median_mps, 9.);
  EXPECT_EQ(first.evidence, Evidence::Unavailable);
  pending_run(detector, 800 * kMs);
  detector.update(1250 * kMs, 9);
  EXPECT_EQ(detector.update(1400 * kMs, 9).value().evidence, Evidence::AtOrAbove);
  EXPECT_EQ(detector.telemetry().peak_buffered, BrakingDetector::kCapacity);
}

TEST(BrakingDetector, PostOverflowPreservesPreSnapshot)
{
  BrakingDetector detector(boundary_config());
  pending_run(detector);
  for (int i = 1; i <= 300; ++i) {
    detector.update(350 * kMs + i, 9);
  }
  const auto event = detector.update(551 * kMs, 9).value();
  EXPECT_EQ(event.pre_median_mps, 10.);
  EXPECT_FALSE(event.post_median_mps);
  EXPECT_FALSE(event.drop_mps);
  EXPECT_GT(detector.telemetry().capacity_losses, 0u);
}

TEST(BrakingDetector, LongBrakeUsesBoundedStorageAndSnapshot)
{
  BrakingDetector detector(kDevelopment);
  detector.update(0, 1000);
  for (int i = 1; i <= 100000; ++i) {
    ASSERT_FALSE(detector.update(i * kMs, 1000 - .003 * i));
  }
  EXPECT_EQ(detector.phase(), Phase::Running);
  EXPECT_EQ(detector.telemetry().peak_buffered, 200u);
  EXPECT_EQ(detector.telemetry().capacity_losses, 0u);
  EXPECT_FALSE(detector.update(100200 * kMs, 700));
  EXPECT_EQ(detector.phase(), Phase::Running);
  EXPECT_FALSE(detector.update(100300 * kMs, 700));
  EXPECT_EQ(detector.phase(), Phase::Pending);
  EXPECT_FALSE(detector.update(100450 * kMs, 700));
  const auto event = detector.update(100550 * kMs, 700).value();
  EXPECT_EQ(event.start.stamp_ns, 88 * kMs);
  EXPECT_EQ(event.end.stamp_ns, 100300 * kMs);
  EXPECT_NEAR(event.pre_median_mps.value(), 1000 - .003 * 43.5, kTolerance);
  EXPECT_EQ(event.post_median_mps, 700.);
}

TEST(BrakingDetector, IndependentInterleavedReplays)
{
  BrakingDetector first(kDevelopment);
  BrakingDetector second(kDevelopment);
  for (int i = 0; i < 60; ++i) {
    const double velocity = 15 - .15 * std::clamp(i - 40, 0, 6);
    const auto a = first.update(i * 50 * kMs, velocity);
    const auto b = second.update(i * 50 * kMs, velocity);
    ASSERT_EQ(a.has_value(), b.has_value());
    if (a) {
      EXPECT_EQ(a->id, 1u);
      EXPECT_EQ(a->id, b->id);
      EXPECT_EQ(a->confirmed_ns, b->confirmed_ns);
      EXPECT_EQ(a->drop_mps, b->drop_mps);
    }
  }
  EXPECT_EQ(first.telemetry().emitted, 1u);
  EXPECT_EQ(second.telemetry().emitted, 1u);
}

}  // namespace
}  // namespace sts_event_detector_cpp
