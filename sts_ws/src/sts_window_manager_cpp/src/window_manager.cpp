// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include "sts_window_manager_cpp/window_manager.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace sts_window_manager_cpp
{
namespace
{

// Inputs are ordered. Unsigned subtraction also covers INT64_MIN to INT64_MAX.
uint64_t elapsed(int64_t later, int64_t earlier)
{
  return static_cast<uint64_t>(later) - static_cast<uint64_t>(earlier);
}

bool usable(const EgoSample & sample)
{
  return std::isfinite(sample.velocity_mps) &&
         (!sample.acceleration_mps2 || std::isfinite(*sample.acceleration_mps2)) &&
         (!sample.jerk_mps3 || std::isfinite(*sample.jerk_mps3));
}

}  // namespace

bool is_complete(const Window & window)
{
  // The closure reason is left out on purpose. A window that closed early can still
  // hold every requested sample, and a ready one can still have lost some.
  return window.start_covered && window.end_covered && !window.samples.empty() &&
         !window.gap_observed && !window.truncated;
}

WindowManager::WindowManager(const WindowConfig & config)
: config_(config)
{
  if (config.pre_context_ns < 0 || config.post_context_ns < 0 || config.retention_ns <= 0 ||
    config.max_gap_ns <= 0 || config.retention_ns < config.pre_context_ns ||
    config.max_history == 0 || config.max_window_samples == 0 || config.max_pending == 0)
  {
    throw std::invalid_argument("Invalid window context, retention or capacity bounds");
  }
}

void WindowManager::remember(const EgoSample & sample)
{
  history_.push_back(sample);
  while (elapsed(sample.stamp_ns, history_.front().stamp_ns) >
    static_cast<uint64_t>(config_.retention_ns))
  {
    last_evicted_ns_ = history_.front().stamp_ns;
    history_.pop_front();
  }
  if (history_.size() > config_.max_history) {
    last_evicted_ns_ = history_.front().stamp_ns;
    history_.pop_front();
    ++telemetry_.history_capacity_losses;
  }
  telemetry_.peak_history = std::max(telemetry_.peak_history, history_.size());
}

void WindowManager::collect(Capture & capture, const EgoSample & sample)
{
  auto & window = capture.window;
  if (sample.stamp_ns < window.requested_start_ns || sample.stamp_ns > window.requested_end_ns) {
    return;
  }
  // Keep the earliest samples so that a truncated window still holds the approach.
  if (window.samples.size() == config_.max_window_samples) {
    window.truncated = true;
    ++telemetry_.truncated_samples;
    return;
  }
  window.samples.push_back(sample);
}

void WindowManager::note_gap(Capture & capture, int64_t earlier_ns, int64_t later_ns) const
{
  // The unobserved span is open at both stamps, so a sample exactly on a
  // requested boundary keeps a gap outside that boundary out of the window.
  if (elapsed(later_ns, earlier_ns) > static_cast<uint64_t>(config_.max_gap_ns) &&
    earlier_ns < capture.window.requested_end_ns && later_ns > capture.window.requested_start_ns)
  {
    capture.window.gap_observed = true;
  }
}

Window WindowManager::freeze(Capture && capture, Closure closure, int64_t decision_ns)
{
  Window window = std::move(capture.window);
  window.closure = closure;
  window.decision_ns = decision_ns;
  // Retained history alone cannot show whether an in-range sample was evicted.
  window.start_covered =
    first_ns_ && *first_ns_ <= window.requested_start_ns && !capture.history_lost;
  window.end_covered = latest_ns_ && *latest_ns_ >= window.requested_end_ns;
  window.complete = is_complete(window);
  switch (closure) {
    case Closure::Ready:
      ++telemetry_.ready;
      break;
    case Closure::CapacityLimit:
      ++telemetry_.capacity_limited;
      break;
    case Closure::EndOfInput:
      ++telemetry_.ended;
      break;
  }
  return window;
}

std::vector<Window> WindowManager::add_sample(const EgoSample & sample)
{
  std::vector<Window> output;
  if (finished_) {
    ++telemetry_.samples_after_finish;
    return output;
  }
  if (!usable(sample)) {
    ++telemetry_.invalid_samples;
    return output;
  }
  if (latest_ns_ && sample.stamp_ns <= *latest_ns_) {
    ++telemetry_.non_increasing_samples;
    return output;
  }

  if (latest_ns_) {
    if (elapsed(sample.stamp_ns, *latest_ns_) > static_cast<uint64_t>(config_.max_gap_ns)) {
      ++telemetry_.gaps;
    }
    for (auto & capture : pending_) {
      note_gap(capture, *latest_ns_, sample.stamp_ns);
    }
  } else {
    first_ns_ = sample.stamp_ns;
  }
  latest_ns_ = sample.stamp_ns;
  remember(sample);
  ++telemetry_.accepted_samples;

  for (auto capture = pending_.begin(); capture != pending_.end(); ) {
    collect(*capture, sample);
    if (sample.stamp_ns >= capture->ready_ns) {
      output.push_back(freeze(std::move(*capture), Closure::Ready, sample.stamp_ns));
      capture = pending_.erase(capture);
    } else {
      ++capture;
    }
  }
  return output;
}

std::vector<Window> WindowManager::add_event(const Trigger & trigger)
{
  std::vector<Window> output;
  if (finished_) {
    ++telemetry_.events_after_finish;
    return output;
  }
  if (trigger.id == 0 || trigger.start_ns >= trigger.end_ns ||
    trigger.end_ns >= trigger.confirmed_ns ||
    trigger.start_ns < std::numeric_limits<int64_t>::min() + config_.pre_context_ns ||
    trigger.end_ns > std::numeric_limits<int64_t>::max() - config_.post_context_ns)
  {
    ++telemetry_.invalid_events;
    return output;
  }
  if (last_confirmed_ns_ && trigger.confirmed_ns <= *last_confirmed_ns_) {
    ++telemetry_.stale_events;
    return output;
  }
  if (trigger.id <= last_event_id_) {
    // A restarted detector counts from one again while source time goes on.
    ++telemetry_.detector_restarts;
    last_event_id_ = 0;
  }
  telemetry_.skipped_event_ids += trigger.id - last_event_id_ - 1;
  last_event_id_ = trigger.id;
  last_confirmed_ns_ = trigger.confirmed_ns;
  ++telemetry_.accepted_events;

  Capture capture;
  auto & window = capture.window;
  window.trigger = trigger;
  window.requested_start_ns = trigger.start_ns - config_.pre_context_ns;
  window.requested_end_ns = trigger.end_ns + config_.post_context_ns;
  capture.ready_ns = std::max(window.requested_end_ns, trigger.confirmed_ns);
  capture.history_lost = last_evicted_ns_ && *last_evicted_ns_ >= window.requested_start_ns;
  auto previous_ns = last_evicted_ns_;
  for (const auto & sample : history_) {
    if (previous_ns) {
      note_gap(capture, *previous_ns, sample.stamp_ns);
    }
    collect(capture, sample);
    previous_ns = sample.stamp_ns;
  }

  if (latest_ns_ && *latest_ns_ >= capture.ready_ns) {
    // Report when the window could first be frozen, independent of callback order.
    const auto decision = std::find_if(
      history_.begin(), history_.end(), [&capture](const EgoSample & sample) {
        return sample.stamp_ns >= capture.ready_ns;
      });
    output.push_back(freeze(std::move(capture), Closure::Ready, decision->stamp_ns));
    return output;
  }
  if (pending_.size() == config_.max_pending) {
    auto & oldest = pending_.front();
    int64_t decision_ns = std::max(oldest.window.trigger.confirmed_ns, trigger.confirmed_ns);
    if (latest_ns_) {
      decision_ns = std::max(decision_ns, *latest_ns_);
    }
    output.push_back(freeze(std::move(oldest), Closure::CapacityLimit, decision_ns));
    pending_.pop_front();
  }
  pending_.push_back(std::move(capture));
  telemetry_.peak_pending = std::max(telemetry_.peak_pending, pending_.size());
  return output;
}

std::vector<Window> WindowManager::finish()
{
  std::vector<Window> output;
  finished_ = true;
  for (auto & capture : pending_) {
    int64_t decision_ns = capture.window.trigger.confirmed_ns;
    if (latest_ns_) {
      decision_ns = std::max(decision_ns, *latest_ns_);
    }
    output.push_back(freeze(std::move(capture), Closure::EndOfInput, decision_ns));
  }
  pending_.clear();
  return output;
}

}  // namespace sts_window_manager_cpp
