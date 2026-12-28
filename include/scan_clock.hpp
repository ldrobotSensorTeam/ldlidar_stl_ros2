// Copyright 2026 Yangyongyu0506
// SPDX-License-Identifier: MIT

// Host clock, sampled by LiPkg when each serial packet passes its CRC check.
// Point stamps are interpolated in reception order. The LD06's wrapping tick
// counter is not a ROS epoch, and polling time is not a measurement timestamp.
#ifndef LDLIDAR_STL_ROS2_SCAN_CLOCK_HPP_
#define LDLIDAR_STL_ROS2_SCAN_CLOCK_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace ldlidar
{
struct ScanTiming
{
  std::uint64_t first_ns = 0;
  double period_s = 0.;
  double step_s = 0.;
};

class ScanClock
{
public:
  bool measure(std::uint64_t first, std::uint64_t last, std::size_t count,
               double spin_hz, std::uint64_t now, ScanTiming & result)
  {
    if (count < 2 || first == 0 || first <= previous_first_ || first < previous_last_ ||
        last <= first || last > now || !(spin_hz > 0.) || !std::isfinite(spin_hz)) {
      return false;
    }
    const double span = static_cast<double>(last - first) * 1e-9;
    const double age = static_cast<double>(now - last) * 1e-9;
    // Reject partial turns and a stalled serial reader. Never invent a time
    // for an invalid revolution or stretch the beams across a dropped scan.
    if (span * spin_hz < 0.7 || span * spin_hz > 1.3 || age * spin_hz > 2.) {
      return false;
    }
    result.first_ns = first;
    result.step_s = span / static_cast<double>(count - 1);
    result.period_s = previous_first_ == 0 ?
        result.step_s * count : static_cast<double>(first - previous_first_) * 1e-9;
    previous_first_ = first;
    previous_last_ = last;
    return true;
  }

private:
  std::uint64_t previous_first_ = 0;
  std::uint64_t previous_last_ = 0;
};
}  // namespace ldlidar

#endif  // LDLIDAR_STL_ROS2_SCAN_CLOCK_HPP_
