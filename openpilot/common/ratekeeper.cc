#include "common/ratekeeper.h"

#include <algorithm>

#include "common/swaglog.h"
#include "common/timing.h"
#include "common/util.h"

RateKeeper::RateKeeper(const std::string &name_, float rate, float print_delay_threshold_)
    : name(name_),
      print_delay_threshold(std::max(0.f, print_delay_threshold_)) {
  interval = 1 / rate;
  last_monitor_time = seconds_since_boot();
  next_frame_time = last_monitor_time + interval;
}

bool RateKeeper::keepTime() {
  bool lagged = monitorTime();
  if (remaining_ > 0) {
    util::sleep_for(remaining_ * 1000);
  }
  return lagged;
}

void RateKeeper::nudgePhase(double delta_s) {
  // Bounded <=5% of interval slew so the 100 Hz control cadence stays smooth while locking phase.
  const double max_step = interval * 0.05;
  next_frame_time += std::clamp(delta_s, -max_step, max_step);
}

bool RateKeeper::monitorTime() {
  ++frame_;
  last_monitor_time = seconds_since_boot();
  remaining_ = next_frame_time - last_monitor_time;

  bool lagged = remaining_ < 0;
  if (lagged) {
    if (print_delay_threshold > 0 && remaining_ < -print_delay_threshold) {
      LOGW("%s lagging by %.2f ms", name.c_str(), -remaining_ * 1000);
    }
    next_frame_time = last_monitor_time + interval;
  } else {
    next_frame_time += interval;
  }
  return lagged;
}
