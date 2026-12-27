// Copyright 2026 Hariharan Chandrasekaran
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#ifndef STS_WINDOW_MANAGER_CPP__WINDOW_MANAGER_HPP_
#define STS_WINDOW_MANAGER_CPP__WINDOW_MANAGER_HPP_

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

namespace sts_window_manager_cpp
{

struct WindowConfig
{
  // Invalid sentinels keep every bound mandatory.
  int64_t pre_context_ns = -1;
  int64_t post_context_ns = -1;
  int64_t retention_ns = 0;
  int64_t max_gap_ns = 0;
  size_t max_history = 0;
  size_t max_window_samples = 0;
  size_t max_pending = 0;
};

// Longitudinal base_link X observation in SI units. An absent derivative is unavailable.
struct EgoSample
{
  int64_t stamp_ns = 0;
  double velocity_mps = 0;
  std::optional<double> acceleration_mps2;
  std::optional<double> jerk_mps3;
};

// Temporal part of one confirmed event. Requires start < end < confirmed.
struct Trigger
{
  uint64_t id = 0;
  int64_t start_ns = 0;
  int64_t end_ns = 0;
  int64_t confirmed_ns = 0;
};

// Why a window closed. This says nothing about whether data are missing.
enum class Closure {Ready, CapacityLimit, EndOfInput};

struct Window
{
  Trigger trigger{};
  int64_t requested_start_ns = 0;
  int64_t requested_end_ns = 0;
  // Source time at which this window could be frozen.
  int64_t decision_ns = 0;
  Closure closure = Closure::Ready;
  bool start_covered = false;
  bool end_covered = false;
  bool gap_observed = false;
  bool truncated = false;
  bool complete = false;
  std::vector<EgoSample> samples;
};

// True when nothing is known to be missing from the requested interval of the accepted stream.
bool is_complete(const Window & window);

struct Telemetry
{
  uint64_t accepted_samples = 0;
  uint64_t invalid_samples = 0;
  uint64_t non_increasing_samples = 0;
  uint64_t gaps = 0;
  uint64_t history_capacity_losses = 0;
  uint64_t truncated_samples = 0;
  uint64_t accepted_events = 0;
  uint64_t invalid_events = 0;
  uint64_t stale_events = 0;
  uint64_t skipped_event_ids = 0;
  uint64_t detector_restarts = 0;
  uint64_t samples_after_finish = 0;
  uint64_t events_after_finish = 0;
  uint64_t ready = 0;
  uint64_t capacity_limited = 0;
  uint64_t ended = 0;
  size_t peak_history = 0;
  size_t peak_pending = 0;
};

// One instance serves one source stream and survives a restarted detector. An event is new
// when its confirmation time advances. Use a new instance after a source rewind.
class WindowManager
{
public:
  explicit WindowManager(const WindowConfig & config);

  // Each call returns the windows it froze. A returned window owns its samples.
  std::vector<Window> add_sample(const EgoSample & sample);
  std::vector<Window> add_event(const Trigger & trigger);

  // Declare the end of both streams and freeze everything pending in acceptance order.
  std::vector<Window> finish();

  const Telemetry & telemetry() const {return telemetry_;}
  size_t buffered() const {return history_.size();}
  size_t pending() const {return pending_.size();}
  bool finished() const {return finished_;}

private:
  struct Capture
  {
    Window window;
    int64_t ready_ns = 0;
    bool history_lost = false;
  };

  void remember(const EgoSample & sample);
  void collect(Capture & capture, const EgoSample & sample);
  void note_gap(Capture & capture, int64_t earlier_ns, int64_t later_ns) const;
  Window freeze(Capture && capture, Closure closure, int64_t decision_ns);

  WindowConfig config_;
  Telemetry telemetry_;
  std::deque<EgoSample> history_;
  std::deque<Capture> pending_;
  std::optional<int64_t> first_ns_;
  std::optional<int64_t> latest_ns_;
  std::optional<int64_t> last_evicted_ns_;
  uint64_t last_event_id_ = 0;
  std::optional<int64_t> last_confirmed_ns_;
  bool finished_ = false;
};

}  // namespace sts_window_manager_cpp

#endif  // STS_WINDOW_MANAGER_CPP__WINDOW_MANAGER_HPP_
