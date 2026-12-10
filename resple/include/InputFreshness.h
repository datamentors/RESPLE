// Copyright 2026 Ardia Robotics. SPDX-License-Identifier: MIT
#pragma once
#include <algorithm>
#include <cmath>

enum class InputFreshness { accept, catch_up, discard_startup, restart };

inline InputFreshness input_freshness(bool initialized, double acquisition_age_ms,
                                      double queue_age_ms, double maximum_age_ms) {
  // Invalid clocks are not a processing backlog. Keep these faults distinct
  // from finite, chronological input that can still be processed faithfully.
  const bool valid_clock = std::isfinite(acquisition_age_ms) &&
      std::isfinite(queue_age_ms) && acquisition_age_ms >= -50.0 && queue_age_ms >= 0;
  if (!valid_clock)
    return initialized ? InputFreshness::restart : InputFreshness::discard_startup;
  if (maximum_age_ms <= 0) return InputFreshness::accept;
  // Never seed the estimator from a driver's startup backlog, even when a
  // running estimator may process a brief continuous backlog to catch up.
  const double limit = initialized ? maximum_age_ms : std::min(maximum_age_ms, 500.0);
  const bool valid = acquisition_age_ms <= limit && queue_age_ms <= limit;
  return valid ? InputFreshness::accept :
      (initialized ? InputFreshness::catch_up : InputFreshness::discard_startup);
}
