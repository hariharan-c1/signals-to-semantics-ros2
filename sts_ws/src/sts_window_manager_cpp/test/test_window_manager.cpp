// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "development_config.hpp"

namespace sts_window_manager_cpp
{
namespace
{

using sts_event_detector_cpp::BrakingDetector;
using sts_event_detector_cpp::Evidence;

constexpr int64_t kMin = std::numeric_limits<int64_t>::min();
constexpr int64_t kMax = std::numeric_limits<int64_t>::max();
// Short brake of the worked example: start, end and confirmation.
constexpr Trigger kShort{1, 2050 * kMs, 2400 * kMs, 2650 * kMs};

EgoSample at(int64_t ms, double velocity = 10)
{
  return {ms * kMs, velocity, std::nullopt, std::nullopt};
}

Trigger event_at(uint64_t id, int64_t ms)
{
  return {id, ms * kMs, (ms + 300) * kMs, (ms + 600) * kMs};
}

void append(std::vector<Window> & all, std::vector<Window> more)
{
  std::move(more.begin(), more.end(), std::back_inserter(all));
}

std::vector<Window> feed(
  WindowManager & manager, int64_t from_ms, int64_t to_ms, int64_t step_ms = 50)
{
  std::vector<Window> all;
  for (int64_t ms = from_ms; ms <= to_ms; ms += step_ms) {
    append(all, manager.add_sample(at(ms)));
  }
  return all;
}

void expect_same(const Window & a, const Window & b)
{
  EXPECT_EQ(a.trigger.id, b.trigger.id);
  EXPECT_EQ(a.requested_start_ns, b.requested_start_ns);
  EXPECT_EQ(a.requested_end_ns, b.requested_end_ns);
  EXPECT_EQ(a.decision_ns, b.decision_ns);
  EXPECT_EQ(a.closure, b.closure);
  EXPECT_EQ(a.start_covered, b.start_covered);
  EXPECT_EQ(a.end_covered, b.end_covered);
  EXPECT_EQ(a.gap_observed, b.gap_observed);
  EXPECT_EQ(a.truncated, b.truncated);
  EXPECT_EQ(a.complete, b.complete);
  ASSERT_EQ(a.samples.size(), b.samples.size());
  for (size_t i = 0; i < a.samples.size(); ++i) {
    EXPECT_EQ(a.samples[i].stamp_ns, b.samples[i].stamp_ns);
    EXPECT_EQ(a.samples[i].velocity_mps, b.samples[i].velocity_mps);
    EXPECT_EQ(a.samples[i].acceleration_mps2, b.samples[i].acceleration_mps2);
    EXPECT_EQ(a.samples[i].jerk_mps3, b.samples[i].jerk_mps3);
  }
}

// Run the real detector beside the manager, as the connected pipeline will.
std::vector<Window> short_brake(int64_t last_ms, WindowManager & manager)
{
  BrakingDetector detector(kDetector);
  std::vector<Window> all;
  for (int64_t ms = 0; ms <= last_ms; ms += 50) {
    const double velocity = 10 - 0.003 * std::clamp<int64_t>(ms - 2000, 0, 300);
    append(all, manager.add_sample(at(ms, velocity)));
    if (const auto candidate = detector.update(ms * kMs, velocity)) {
      append(all, manager.add_event(to_trigger(*candidate)));
    }
  }
  return all;
}

TEST(WindowManager, RejectsInvalidConfiguration)
{
  EXPECT_THROW(WindowManager{WindowConfig{}}, std::invalid_argument);
  for (auto member : {&WindowConfig::pre_context_ns, &WindowConfig::post_context_ns,
      &WindowConfig::retention_ns, &WindowConfig::max_gap_ns})
  {
    auto config = kDevelopment;
    config.*member = -1;
    EXPECT_THROW(WindowManager{config}, std::invalid_argument);
  }
  for (auto member : {&WindowConfig::retention_ns, &WindowConfig::max_gap_ns}) {
    auto config = kDevelopment;
    config.*member = 0;
    EXPECT_THROW(WindowManager{config}, std::invalid_argument);
  }
  for (auto member : {&WindowConfig::max_history, &WindowConfig::max_window_samples,
      &WindowConfig::max_pending})
  {
    auto config = kDevelopment;
    config.*member = 0;
    EXPECT_THROW(WindowManager{config}, std::invalid_argument);
  }
  auto config = kDevelopment;
  config.retention_ns = config.pre_context_ns - 1;
  EXPECT_THROW(WindowManager{config}, std::invalid_argument);
  config.retention_ns = config.pre_context_ns;
  EXPECT_NO_THROW(WindowManager{config});
  config.pre_context_ns = config.post_context_ns = 0;
  EXPECT_NO_THROW(WindowManager{config});
}

TEST(Completeness, NeedsCoverageSamplesContinuityAndNoTruncation)
{
  Window window;
  EXPECT_FALSE(is_complete(window));
  window.start_covered = window.end_covered = true;
  window.samples.push_back(at(0));
  EXPECT_TRUE(is_complete(window));
  for (auto member : {&Window::start_covered, &Window::end_covered}) {
    auto partial = window;
    partial.*member = false;
    EXPECT_FALSE(is_complete(partial));
  }
  for (auto member : {&Window::gap_observed, &Window::truncated}) {
    auto partial = window;
    partial.*member = true;
    EXPECT_FALSE(is_complete(partial));
  }
  auto empty = window;
  empty.samples.clear();
  EXPECT_FALSE(is_complete(empty));
}

TEST(Completeness, DoesNotDependOnTheClosureReason)
{
  Window window;
  window.start_covered = window.end_covered = true;
  window.samples.push_back(at(0));
  for (auto closure : {Closure::Ready, Closure::CapacityLimit, Closure::EndOfInput}) {
    window.closure = closure;
    EXPECT_TRUE(is_complete(window));
  }
}

TEST(WindowManager, WorkedExampleIsReadyAndCompleteWithBothEndpoints)
{
  WindowManager manager(kDevelopment);
  EXPECT_TRUE(short_brake(4350, manager).empty());
  EXPECT_EQ(manager.pending(), 1u);
  const auto windows = manager.add_sample(at(4400));
  ASSERT_EQ(windows.size(), 1u);
  const auto & window = windows.front();
  EXPECT_EQ(window.trigger.id, 1u);
  EXPECT_EQ(window.trigger.start_ns, kShort.start_ns);
  EXPECT_EQ(window.trigger.end_ns, kShort.end_ns);
  EXPECT_EQ(window.trigger.confirmed_ns, kShort.confirmed_ns);
  EXPECT_EQ(window.closure, Closure::Ready);
  EXPECT_TRUE(window.complete);
  EXPECT_EQ(window.requested_start_ns, 50 * kMs);
  EXPECT_EQ(window.requested_end_ns, 4400 * kMs);
  EXPECT_EQ(window.decision_ns, 4400 * kMs);
  ASSERT_EQ(window.samples.size(), 88u);
  EXPECT_EQ(window.samples.front().stamp_ns, 50 * kMs);
  EXPECT_EQ(window.samples.back().stamp_ns, 4400 * kMs);
  EXPECT_TRUE(manager.finish().empty());
}

TEST(WindowManager, WorkedExampleEndingEarlyIsPartial)
{
  WindowManager manager(kDevelopment);
  EXPECT_TRUE(short_brake(3500, manager).empty());
  const auto windows = manager.finish();
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].closure, Closure::EndOfInput);
  EXPECT_FALSE(windows[0].complete);
  EXPECT_TRUE(windows[0].start_covered);
  EXPECT_FALSE(windows[0].end_covered);
  EXPECT_FALSE(windows[0].gap_observed);
  EXPECT_EQ(windows[0].samples.size(), 70u);
  EXPECT_EQ(windows[0].decision_ns, 3500 * kMs);
}

TEST(WindowManager, WorkedExampleWithoutConfirmationHasNoWindow)
{
  WindowManager manager(kDevelopment);
  EXPECT_TRUE(short_brake(2600, manager).empty());
  EXPECT_TRUE(manager.finish().empty());
  EXPECT_EQ(manager.telemetry().accepted_events, 0u);
}

TEST(WindowManager, EndOfInputCanBeComplete)
{
  auto config = kDevelopment;
  config.post_context_ns = 100 * kMs;
  WindowManager manager(config);
  feed(manager, 0, 2600);
  // The post-context is covered, but readiness also waits for the confirmation stamp.
  EXPECT_TRUE(manager.add_event(kShort).empty());
  const auto windows = manager.finish();
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].closure, Closure::EndOfInput);
  EXPECT_TRUE(windows[0].complete);
  EXPECT_EQ(windows[0].samples.size(), 50u);
  EXPECT_EQ(windows[0].decision_ns, 2650 * kMs);
}

TEST(WindowManager, IncludesExactBoundariesOnly)
{
  WindowManager manager(kDevelopment);
  const int64_t start = 50 * kMs;
  const int64_t end = 4400 * kMs;
  manager.add_sample({start - 1, 1, std::nullopt, std::nullopt});
  manager.add_sample({start, 2, std::nullopt, std::nullopt});
  feed(manager, 100, 4350);
  EXPECT_TRUE(manager.add_event(kShort).empty());
  // A boundary between samples is satisfied by the next sample, which stays outside.
  EXPECT_TRUE(manager.add_sample({end - 1, 3, std::nullopt, std::nullopt}).empty());
  const auto windows = manager.add_sample({end + 1, 4, std::nullopt, std::nullopt});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_TRUE(windows[0].complete);
  EXPECT_EQ(windows[0].samples.front().stamp_ns, start);
  EXPECT_EQ(windows[0].samples.back().stamp_ns, end - 1);
  EXPECT_EQ(windows[0].decision_ns, end + 1);
}

TEST(WindowManager, DeliveryOrderDoesNotChangeTheWindow)
{
  std::optional<Window> reference;
  // Deliver after the sample at this stamp: before confirmation, during
  // post-context, on the ready sample, and long after the interval.
  for (int64_t arrival : {0, 2600, 2650, 3500, 4350, 4400, 5000, 9000}) {
    SCOPED_TRACE(arrival);
    WindowManager manager(kDevelopment);
    auto windows = feed(manager, 0, arrival);
    append(windows, manager.add_event(kShort));
    append(windows, feed(manager, arrival + 50, 10000));
    ASSERT_EQ(windows.size(), 1u);
    EXPECT_TRUE(windows[0].complete);
    EXPECT_EQ(windows[0].decision_ns, 4400 * kMs);
    if (reference) {
      expect_same(windows[0], *reference);
    }
    reference = windows[0];
  }
}

TEST(WindowManager, LateDecisionIgnoresCallbackDelay)
{
  auto config = kDevelopment;
  config.post_context_ns = 100 * kMs;
  for (int64_t arrival : {2600, 2650, 2850}) {
    WindowManager manager(config);
    auto windows = feed(manager, 0, arrival);
    append(windows, manager.add_event(kShort));
    append(windows, feed(manager, arrival + 50, 3000));
    ASSERT_EQ(windows.size(), 1u);
    EXPECT_EQ(windows[0].decision_ns, 2650 * kMs) << arrival;
  }
}

TEST(WindowManager, HistoryIsBoundedByDurationThenCount)
{
  auto config = kDevelopment;
  config.pre_context_ns = 100 * kMs;
  config.retention_ns = 1000 * kMs;
  WindowManager by_time(config);
  feed(by_time, 0, 5000);
  EXPECT_EQ(by_time.buffered(), 21u);  // The closed interval keeps the exact edge.
  EXPECT_EQ(by_time.telemetry().history_capacity_losses, 0u);
  config.max_history = 5;
  WindowManager by_count(config);
  feed(by_count, 0, 5000);
  EXPECT_EQ(by_count.buffered(), 5u);
  EXPECT_EQ(by_count.telemetry().history_capacity_losses, 96u);
  EXPECT_EQ(by_count.telemetry().peak_history, 5u);
}

TEST(WindowManager, PendingCaptureOutlivesHistoryEviction)
{
  auto config = kDevelopment;
  config.retention_ns = 2700 * kMs;
  WindowManager manager(config);
  feed(manager, 0, 2650);
  EXPECT_TRUE(manager.add_event(kShort).empty());
  const auto windows = feed(manager, 2700, 4400);
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_LT(manager.buffered(), windows[0].samples.size());
  EXPECT_TRUE(windows[0].complete);
  EXPECT_EQ(windows[0].samples.size(), 88u);
}

TEST(WindowManager, StartCoverageNeedsAnEarlierSampleAndNoLoss)
{
  WindowManager late_start(kDevelopment);
  feed(late_start, 100, 4350);
  late_start.add_event(kShort);
  auto windows = late_start.add_sample(at(4400));
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_FALSE(windows[0].start_covered);
  EXPECT_TRUE(windows[0].end_covered);
  EXPECT_FALSE(windows[0].complete);

  // At 10 Hz the oldest retained sample lies after the requested start. That is
  // still full coverage when only the sample before the start was evicted.
  for (const int64_t retention_ms : {2600, 2500}) {
    const bool covered = retention_ms == 2600;
    auto config = kDevelopment;
    config.retention_ns = retention_ms * kMs;
    WindowManager manager(config);
    feed(manager, 0, 2700, 100);
    manager.add_event(kShort);
    windows = feed(manager, 2800, 4400, 100);
    ASSERT_EQ(windows.size(), 1u);
    EXPECT_EQ(windows[0].samples.front().stamp_ns, (2700 - retention_ms) * kMs);
    EXPECT_EQ(windows[0].start_covered, covered);
    EXPECT_EQ(windows[0].complete, covered);
  }
}

TEST(WindowManager, LosingTheExactStartSampleIsNotCovered)
{
  auto config = kDevelopment;
  config.retention_ns = 2600 * kMs;
  WindowManager manager(config);
  feed(manager, 0, 2700);  // Evicts 0 and the requested start at 50 ms.
  manager.add_event(kShort);
  const auto windows = feed(manager, 2750, 4400);
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_FALSE(windows[0].start_covered);
  EXPECT_FALSE(windows[0].gap_observed);
  EXPECT_FALSE(windows[0].complete);
}

TEST(WindowManager, EventAfterEvictionIsPartialAndStillReported)
{
  auto config = kDevelopment;
  config.retention_ns = 3000 * kMs;
  WindowManager manager(config);
  feed(manager, 0, 6000);
  auto windows = manager.add_event(kShort);
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].closure, Closure::Ready);
  EXPECT_FALSE(windows[0].start_covered);
  EXPECT_FALSE(windows[0].complete);
  EXPECT_EQ(windows[0].samples.front().stamp_ns, 3000 * kMs);
  EXPECT_EQ(windows[0].decision_ns, 4400 * kMs);

  // The ready sample itself is gone, so the earliest retained later stamp is used.
  feed(manager, 6050, 12000);
  windows = manager.add_event({2, 2100 * kMs, 2450 * kMs, 2700 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_TRUE(windows[0].samples.empty());
  EXPECT_FALSE(windows[0].complete);
  EXPECT_EQ(windows[0].decision_ns, 9000 * kMs);
}

TEST(WindowManager, DetectsGapsOnlyWhereTheyIntersectTheInterval)
{
  struct Case
  {
    int64_t before_ms;
    int64_t after_ms;
    bool gap;
  };
  // Requested interval is 50 to 4400 ms, and the limit is 250 ms. Each pair holds a
  // harmless span and one that counts: at the limit and above it,
  // ending on the start and crossing it, beginning on the end and crossing it.
  const std::vector<Case> cases{
    {1000, 1250, false}, {1000, 1251, true},
    {-300, 50, false}, {-300, 51, true},
    {4400, 4800, false}, {4399, 4800, true}};
  for (const auto & test : cases) {
    SCOPED_TRACE(test.before_ms);
    for (bool event_first : {true, false}) {
      WindowManager manager(kDevelopment);
      std::vector<Window> windows;
      if (event_first) {
        append(windows, manager.add_event(kShort));
      }
      append(windows, feed(manager, test.before_ms - 5000, test.before_ms));
      append(windows, feed(manager, test.after_ms, 6000));
      if (!event_first) {
        append(windows, manager.add_event(kShort));
      }
      ASSERT_EQ(windows.size(), 1u);
      EXPECT_EQ(windows[0].gap_observed, test.gap);
      EXPECT_EQ(windows[0].complete, !test.gap);
      EXPECT_TRUE(windows[0].start_covered && windows[0].end_covered);
    }
  }
}

TEST(WindowManager, GapAcrossTheLastEvictedSampleIsVisible)
{
  auto config = kDevelopment;
  config.retention_ns = 2600 * kMs;
  WindowManager manager(config);
  // Evicting the stamp at 0 leaves 400 ms as the oldest retained sample.
  manager.add_sample(at(0));
  feed(manager, 400, 2650);
  manager.add_event(kShort);
  const auto windows = feed(manager, 2700, 4400);
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_TRUE(windows[0].start_covered);
  EXPECT_TRUE(windows[0].gap_observed);
  EXPECT_FALSE(windows[0].complete);
}

TEST(WindowManager, OverlappingWindowsShareSamplesAndCanCloseTogether)
{
  WindowManager manager(kDevelopment);
  feed(manager, 0, 3650);
  EXPECT_TRUE(manager.add_event(kShort).empty());
  EXPECT_TRUE(manager.add_event({2, 3000 * kMs, 3400 * kMs, 3650 * kMs}).empty());
  EXPECT_EQ(manager.pending(), 2u);
  feed(manager, 3700, 4350);
  const auto windows = manager.add_sample(at(5400));
  ASSERT_EQ(windows.size(), 2u);
  EXPECT_EQ(windows[0].trigger.id, 1u);
  EXPECT_EQ(windows[1].trigger.id, 2u);
  EXPECT_EQ(windows[0].samples.back().stamp_ns, 4350 * kMs);
  EXPECT_EQ(windows[1].samples.front().stamp_ns, 1000 * kMs);
  EXPECT_EQ(windows[1].samples.back().stamp_ns, 5400 * kMs);
  EXPECT_EQ(manager.telemetry().ready, 2u);
  EXPECT_EQ(manager.pending(), 0u);
}

TEST(WindowManager, PreservesSignedValuesAndValidity)
{
  WindowManager manager({0, 0, 1000 * kMs, 250 * kMs, 8, 8, 1});
  manager.add_sample({0, -0.05, -1.5, std::nullopt});
  manager.add_sample({100 * kMs, -0.0, 0.0, -2.5});
  manager.add_sample({200 * kMs, 3, std::nullopt, std::nullopt});
  const auto windows = manager.add_event({1, 0, 100 * kMs, 200 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  ASSERT_EQ(windows[0].samples.size(), 2u);
  EXPECT_EQ(windows[0].samples[0].velocity_mps, -0.05);
  EXPECT_EQ(windows[0].samples[0].acceleration_mps2, -1.5);
  EXPECT_FALSE(windows[0].samples[0].jerk_mps3);
  EXPECT_EQ(windows[0].samples[1].acceleration_mps2, 0.0);
  EXPECT_EQ(windows[0].samples[1].jerk_mps3, -2.5);
}

TEST(WindowManager, RejectedSamplesChangeNothing)
{
  WindowManager clean(kDevelopment);
  WindowManager noisy(kDevelopment);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  std::vector<Window> expected;
  std::vector<Window> actual;
  for (int64_t ms = 0; ms <= 4400; ms += 50) {
    append(expected, clean.add_sample(at(ms)));
    append(actual, noisy.add_sample(at(ms)));
    // A rejected later stamp must not advance the watermark.
    EXPECT_TRUE(noisy.add_sample({90000 * kMs, nan, std::nullopt, std::nullopt}).empty());
    EXPECT_TRUE(noisy.add_sample({90000 * kMs, 1, inf, std::nullopt}).empty());
    EXPECT_TRUE(noisy.add_sample({90000 * kMs, 1, 1, nan}).empty());
    EXPECT_TRUE(noisy.add_sample(at(ms, 99)).empty());
    EXPECT_TRUE(noisy.add_sample(at(ms - 25, 99)).empty());
    if (ms == 2650) {
      append(expected, clean.add_event(kShort));
      append(actual, noisy.add_event(kShort));
    }
  }
  ASSERT_EQ(expected.size(), 1u);
  ASSERT_EQ(actual.size(), 1u);
  expect_same(actual[0], expected[0]);
  EXPECT_EQ(noisy.telemetry().accepted_samples, 89u);
  EXPECT_EQ(noisy.telemetry().invalid_samples, 3u * 89u);
  EXPECT_EQ(noisy.telemetry().non_increasing_samples, 2u * 89u);
  EXPECT_EQ(noisy.telemetry().gaps, 0u);
}

TEST(WindowManager, EventIdentityRules)
{
  WindowManager manager(kDevelopment);
  manager.add_event(event_at(3, 1000));  // The run lost events 1 and 2.
  EXPECT_EQ(manager.telemetry().skipped_event_ids, 2u);
  manager.add_event(event_at(3, 1000));  // duplicate
  manager.add_event(event_at(2, 500));  // older event
  manager.add_event(event_at(4, 1000));  // confirmation did not advance
  EXPECT_EQ(manager.telemetry().stale_events, 3u);
  manager.add_event(event_at(6, 2000));
  EXPECT_EQ(manager.telemetry().skipped_event_ids, 4u);
  EXPECT_EQ(manager.telemetry().accepted_events, 2u);
  EXPECT_EQ(manager.telemetry().detector_restarts, 0u);
  EXPECT_EQ(manager.pending(), 2u);
}

TEST(WindowManager, RestartedDetectorKeepsHistoryAndOpenWindows)
{
  WindowManager manager(kDevelopment);
  std::vector<Window> windows;
  for (int64_t ms = 0; ms <= 9000; ms += 50) {
    append(windows, manager.add_sample(at(ms, 15)));
    if (ms == 2650) {
      append(windows, manager.add_event({1, 2050 * kMs, 2400 * kMs, 2650 * kMs}));
    } else if (ms == 3650) {
      // The second run repeats ID 1 while the first window is still open.
      append(windows, manager.add_event({1, 3050 * kMs, 3400 * kMs, 3650 * kMs}));
    } else if (ms == 4650) {
      // The third run repeats an ID and has lost its first event.
      append(windows, manager.add_event({2, 4050 * kMs, 4400 * kMs, 4650 * kMs}));
      append(windows, manager.add_event({1, 4050 * kMs, 4400 * kMs, 4650 * kMs}));
    } else if (ms == 5650) {
      append(windows, manager.add_event({2, 5050 * kMs, 5400 * kMs, 5650 * kMs}));
    }
  }
  ASSERT_EQ(windows.size(), 4u);
  for (size_t i = 0; i < windows.size(); ++i) {
    EXPECT_EQ(windows[i].trigger.confirmed_ns, (2650 + 1000 * static_cast<int64_t>(i)) * kMs);
    EXPECT_EQ(windows[i].closure, Closure::Ready);
    EXPECT_TRUE(windows[i].complete);
    EXPECT_EQ(windows[i].samples.size(), 88u);
  }
  EXPECT_EQ(manager.telemetry().detector_restarts, 2u);  // events 2 and 4
  EXPECT_EQ(manager.telemetry().stale_events, 1u);
  EXPECT_EQ(manager.telemetry().skipped_event_ids, 1u);  // only the lost first ID of run four
}

TEST(WindowManager, RejectsMalformedAndOverflowingEvents)
{
  WindowManager manager(kDevelopment);
  const int64_t pre = kDevelopment.pre_context_ns;
  const int64_t post = kDevelopment.post_context_ns;
  const std::vector<Trigger> malformed{
    {0, 1, 2, 3}, {1, 2, 2, 3}, {1, 3, 2, 4}, {1, 1, 3, 3}, {1, 1, 3, 2},
    {1, kMin + pre - 1, 0, 1}, {1, 0, kMax - post + 1, kMax}};
  for (const auto & bad : malformed) {
    EXPECT_TRUE(manager.add_event(bad).empty());
  }
  EXPECT_EQ(manager.telemetry().invalid_events, 7u);
  EXPECT_EQ(manager.telemetry().accepted_events, 0u);
  // A rejected event consumes no ID, and both exact limits are usable.
  manager.add_event({1, kMin + pre, kMax - post, kMax});
  EXPECT_EQ(manager.telemetry().accepted_events, 1u);
  EXPECT_EQ(manager.telemetry().skipped_event_ids, 0u);
  manager.add_sample({kMin, 1, std::nullopt, std::nullopt});
  const auto windows = manager.add_sample({kMax, 1, std::nullopt, std::nullopt});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].requested_start_ns, kMin);
  EXPECT_EQ(windows[0].requested_end_ns, kMax);
  EXPECT_TRUE(windows[0].gap_observed);
  EXPECT_EQ(manager.buffered(), 1u);
}

TEST(WindowManager, NegativeEpochMatchesPositiveEpoch)
{
  const int64_t shift = 100000 * kMs;
  WindowManager positive(kDevelopment);
  WindowManager negative(kDevelopment);
  std::vector<Window> a;
  std::vector<Window> b;
  positive.add_event(kShort);
  negative.add_event(
    {1, kShort.start_ns - shift, kShort.end_ns - shift, kShort.confirmed_ns - shift});
  for (int64_t ms = 0; ms <= 4400; ms += 50) {
    append(a, positive.add_sample(at(ms)));
    append(b, negative.add_sample(at(ms - 100000)));
  }
  ASSERT_EQ(a.size(), 1u);
  ASSERT_EQ(b.size(), 1u);
  EXPECT_EQ(b[0].samples.size(), 88u);
  EXPECT_TRUE(b[0].complete);
  EXPECT_EQ(b[0].decision_ns, a[0].decision_ns - shift);
}

TEST(WindowManager, CaptureCapKeepsTheApproachAndStaysReady)
{
  auto config = kDevelopment;
  config.max_window_samples = 10;
  WindowManager manager(config);
  feed(manager, 0, 2650);
  manager.add_event(kShort);
  const auto windows = feed(manager, 2700, 4400);
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].closure, Closure::Ready);
  EXPECT_TRUE(windows[0].truncated);
  EXPECT_FALSE(windows[0].complete);
  EXPECT_TRUE(windows[0].start_covered && windows[0].end_covered);
  ASSERT_EQ(windows[0].samples.size(), 10u);
  EXPECT_EQ(windows[0].samples.front().stamp_ns, 50 * kMs);
  EXPECT_EQ(windows[0].samples.back().stamp_ns, 500 * kMs);
  EXPECT_EQ(manager.telemetry().truncated_samples, 78u);
}

TEST(WindowManager, PendingLimitFreezesTheOldestAndAdmitsTheNew)
{
  auto config = kDevelopment;
  config.max_pending = 2;
  WindowManager manager(config);
  feed(manager, 0, 3000);
  EXPECT_TRUE(manager.add_event(kShort).empty());
  EXPECT_TRUE(manager.add_event({2, 2200 * kMs, 2500 * kMs, 2750 * kMs}).empty());
  auto windows = manager.add_event({3, 2300 * kMs, 2600 * kMs, 2850 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].trigger.id, 1u);
  EXPECT_EQ(windows[0].closure, Closure::CapacityLimit);
  EXPECT_FALSE(windows[0].end_covered);
  EXPECT_FALSE(windows[0].complete);
  EXPECT_EQ(windows[0].samples.size(), 60u);
  EXPECT_EQ(windows[0].decision_ns, 3000 * kMs);  // The latest ego stamp is newest here.
  // A new confirmation ahead of the ego stream becomes the decision time.
  windows = manager.add_event({4, 2400 * kMs, 2700 * kMs, 3200 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].trigger.id, 2u);
  EXPECT_EQ(windows[0].decision_ns, 3200 * kMs);
  EXPECT_EQ(manager.telemetry().peak_pending, 2u);
  EXPECT_EQ(manager.telemetry().capacity_limited, 2u);
}

TEST(WindowManager, CapacityClosureCanStillBeComplete)
{
  auto config = kDevelopment;
  config.max_pending = 1;
  config.post_context_ns = 0;
  WindowManager manager(config);
  manager.add_event({1, 3000 * kMs, 3500 * kMs, 3600 * kMs});
  feed(manager, 0, 3500);
  // Event 1 holds its whole interval and only waits for its confirmation stamp.
  const auto windows = manager.add_event({2, 3300 * kMs, 3500 * kMs, 3650 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].trigger.id, 1u);
  EXPECT_EQ(windows[0].closure, Closure::CapacityLimit);
  EXPECT_TRUE(windows[0].complete);
  EXPECT_EQ(manager.pending(), 1u);
}

TEST(WindowManager, PendingLimitWithoutAnyEgoSampleUsesTheConfirmations)
{
  auto config = kDevelopment;
  config.max_pending = 1;
  WindowManager manager(config);
  EXPECT_TRUE(manager.add_event(kShort).empty());
  const auto windows = manager.add_event({2, 2200 * kMs, 2500 * kMs, 2750 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].trigger.id, 1u);
  EXPECT_EQ(windows[0].closure, Closure::CapacityLimit);
  EXPECT_TRUE(windows[0].samples.empty());
  EXPECT_FALSE(windows[0].complete);
  EXPECT_EQ(windows[0].decision_ns, 2750 * kMs);
}

TEST(WindowManager, AlreadyReadyEventLeavesAnOlderPendingWindowAlone)
{
  auto config = kDevelopment;
  config.max_pending = 1;
  config.post_context_ns = 1000 * kMs;
  WindowManager manager(config);
  feed(manager, 0, 3600);
  // Event 1 waits until 4.5 s. Event 2 ended earlier, so it needs no pending place.
  EXPECT_TRUE(manager.add_event({1, 3000 * kMs, 3500 * kMs, 3550 * kMs}).empty());
  auto windows = manager.add_event({2, 2100 * kMs, 2500 * kMs, 3600 * kMs});
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].trigger.id, 2u);
  EXPECT_EQ(windows[0].closure, Closure::Ready);
  EXPECT_TRUE(windows[0].complete);
  EXPECT_EQ(manager.pending(), 1u);
  windows = feed(manager, 3650, 4500);
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_EQ(windows[0].trigger.id, 1u);
  EXPECT_EQ(windows[0].closure, Closure::Ready);
  EXPECT_TRUE(windows[0].complete);
}

TEST(WindowManager, FinishClosesOnceInAcceptanceOrder)
{
  WindowManager manager(kDevelopment);
  feed(manager, 0, 2700);
  manager.add_event(kShort);
  manager.add_event({2, 2200 * kMs, 2500 * kMs, 2750 * kMs});
  const auto windows = manager.finish();
  ASSERT_EQ(windows.size(), 2u);
  EXPECT_EQ(windows[0].trigger.id, 1u);
  EXPECT_EQ(windows[0].decision_ns, 2700 * kMs);
  EXPECT_EQ(windows[1].trigger.id, 2u);
  EXPECT_EQ(windows[1].decision_ns, 2750 * kMs);
  EXPECT_TRUE(manager.finished());
  EXPECT_TRUE(manager.finish().empty());
  const size_t buffered = manager.buffered();
  EXPECT_TRUE(manager.add_sample(at(5000)).empty());
  EXPECT_TRUE(manager.add_event({3, 2300 * kMs, 2600 * kMs, 2850 * kMs}).empty());
  EXPECT_EQ(manager.telemetry().samples_after_finish, 1u);
  EXPECT_EQ(manager.telemetry().events_after_finish, 1u);
  EXPECT_EQ(manager.telemetry().accepted_samples, 55u);
  EXPECT_EQ(manager.telemetry().accepted_events, 2u);
  EXPECT_EQ(manager.telemetry().ended, 2u);
  EXPECT_EQ(manager.buffered(), buffered);
}

TEST(WindowManager, FinishWithoutEgoOrEvents)
{
  WindowManager idle(kDevelopment);
  EXPECT_TRUE(idle.finish().empty());
  EXPECT_TRUE(idle.finished());
  WindowManager deaf(kDevelopment);
  deaf.add_event(kShort);
  const auto windows = deaf.finish();
  ASSERT_EQ(windows.size(), 1u);
  EXPECT_TRUE(windows[0].samples.empty());
  EXPECT_FALSE(windows[0].start_covered);
  EXPECT_FALSE(windows[0].end_covered);
  EXPECT_FALSE(windows[0].complete);
  EXPECT_EQ(windows[0].decision_ns, kShort.confirmed_ns);
}

TEST(WindowManager, FrozenWindowIsUnaffectedByLaterInput)
{
  WindowManager manager(kDevelopment);
  manager.add_event(kShort);
  const auto windows = feed(manager, 0, 4400);
  ASSERT_EQ(windows.size(), 1u);
  const Window copy = windows[0];
  feed(manager, 4450, 60000);
  manager.finish();
  expect_same(windows[0], copy);
}

TEST(WindowManager, FreshInstanceReplaysExactly)
{
  WindowManager first(kDevelopment);
  WindowManager second(kDevelopment);
  const auto a = short_brake(6000, first);
  const auto b = short_brake(6000, second);
  ASSERT_EQ(a.size(), 1u);
  ASSERT_EQ(b.size(), 1u);
  expect_same(a[0], b[0]);
}

TEST(WindowManager, EveryEvidenceClassGetsAWindow)
{
  struct Case
  {
    int64_t brake_ms;
    double rate;
    bool dropout;
    Evidence evidence;
  };
  // The filter ends the last brake 150 ms after release. Data stop right there,
  // so no velocity follows the end within the evidence window.
  const std::vector<Case> cases{
    {1000, 3, false, Evidence::AtOrAbove}, {300, 2.5, false, Evidence::Below},
    {600, 3, true, Evidence::Unavailable}};
  for (const auto & test : cases) {
    BrakingDetector detector(kDetector);
    WindowManager manager(kDevelopment);
    std::vector<Window> windows;
    std::optional<Evidence> evidence;
    for (int64_t ms = 0; ms <= 8000; ms += 50) {
      const int64_t end = 2000 + test.brake_ms;
      if (test.dropout && ms > end + 150 && ms < end + 500) {
        continue;
      }
      const auto braked_ms = std::clamp<int64_t>(ms - 2000, 0, test.brake_ms);
      const double velocity = 15 - test.rate * braked_ms / 1000;
      append(windows, manager.add_sample(at(ms, velocity)));
      if (const auto candidate = detector.update(ms * kMs, velocity)) {
        evidence = candidate->evidence;
        append(windows, manager.add_event(to_trigger(*candidate)));
      }
    }
    ASSERT_TRUE(evidence);
    EXPECT_EQ(*evidence, test.evidence);
    ASSERT_EQ(windows.size(), 1u);
    EXPECT_EQ(windows[0].complete, !test.dropout);
    EXPECT_EQ(windows[0].gap_observed, test.dropout);
  }
}

TEST(WindowManager, MemoryStaysBoundedOnALongDenseStream)
{
  WindowManager manager(kDevelopment);
  uint64_t id = 0;
  size_t largest = 0;
  // Ten minutes at 1 kHz exceed the count caps before the retention limit.
  for (int64_t ms = 0; ms <= 600000; ++ms) {
    for (const auto & window : manager.add_sample(at(ms))) {
      largest = std::max(largest, window.samples.size());
      EXPECT_TRUE(window.truncated);
    }
    if (ms % 5000 == 4000) {
      manager.add_event({++id, (ms - 1000) * kMs, (ms - 250) * kMs, ms * kMs});
    }
  }
  EXPECT_EQ(manager.telemetry().peak_history, kDevelopment.max_history);
  EXPECT_EQ(largest, kDevelopment.max_window_samples);
  EXPECT_EQ(manager.telemetry().ready + manager.pending(), id);
  EXPECT_LE(manager.telemetry().peak_pending, 2u);
}

}  // namespace
}  // namespace sts_window_manager_cpp
