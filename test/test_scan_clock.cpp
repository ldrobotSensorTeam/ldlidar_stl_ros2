// Copyright 2026 Yangyongyu0506
// SPDX-License-Identifier: MIT

// Clock regression tests for the LD06. No ROS graph or serial port.
#include <gtest/gtest.h>
#include <cmath>
#include <limits>
#include "lipkg.h"
#include "scan_clock.hpp"

namespace ldlidar {
uint8_t CalCRC8(const uint8_t * data, uint16_t data_len);
}

namespace {
constexpr uint64_t kEpoch = 1798393542465417615ULL;
constexpr uint64_t kSpan = 100000000;

TEST(ScanClock, SeparatesAgePeriodAndBeamSpan)
{
  ldlidar::ScanClock c;
  ldlidar::ScanTiming t;
  ASSERT_TRUE(c.measure(kEpoch, kEpoch + kSpan, 501, 10., kEpoch + 120000000, t));
  EXPECT_EQ(t.first_ns, kEpoch);
  EXPECT_NEAR(t.step_s * 500, 0.1, 1e-12);
  const auto next = kEpoch + 202000000;
  ASSERT_TRUE(c.measure(next, next + kSpan, 502, 10., next + 105000000, t));
  EXPECT_EQ(t.first_ns, next);
  EXPECT_NEAR(t.period_s, 0.202, 1e-12);
  EXPECT_NEAR(t.step_s * 501, 0.1, 1e-12);
}

TEST(ScanClock, InvalidFramesCannotPoisonNextPeriod)
{
  ldlidar::ScanClock c;
  ldlidar::ScanTiming t;
  const auto end = kEpoch + kSpan;
  ASSERT_TRUE(c.measure(kEpoch, end, 500, 10., end, t));
  EXPECT_FALSE(c.measure(kEpoch, end, 500, 10., end, t));
  EXPECT_FALSE(c.measure(end - 1, end + kSpan, 500, 10., end + kSpan, t));
  const auto p = end + 1000000;
  EXPECT_FALSE(c.measure(p, p + kSpan, 1, 10., p + kSpan, t));
  EXPECT_FALSE(c.measure(p, p - 1, 503, 10., p + kSpan, t));
  EXPECT_FALSE(c.measure(p, p + kSpan, 503, NAN, p + kSpan, t));
  EXPECT_FALSE(c.measure(p, p + 20000000, 503, 10., p + kSpan, t));
  EXPECT_FALSE(c.measure(p, p + kSpan, 503, 10., p, t));
  EXPECT_FALSE(c.measure(p, p + kSpan, 503, 10., p + 1000000000, t));
  ASSERT_TRUE(c.measure(p, p + kSpan, 503, 10., p + kSpan, t));
  EXPECT_NEAR(t.period_s, .101, 1e-12);
}

TEST(ScanClock, PacketBoundariesAtRealEpochHaveNoDuplicates)
{
  ldlidar::LiPkg sdk;
  sdk.SetProductType(ldlidar::LDType::LD_06);
  sdk.EnableFilter(false);
  uint64_t now = kEpoch;
  sdk.RegisterTimestampGetFunctional([&now]() {return now;});
  uint64_t previous = 0;
  int turns = 0;
  for (int i = 0; i < 401; ++i) {
    now = kEpoch + uint64_t(i) * 2500013;
    ldlidar::LiDARFrameTypeDef frame{};
    frame.header = ldlidar::PKG_HEADER;
    frame.ver_len = ldlidar::PKG_VER_LEN;
    frame.speed = 3600;
    frame.timestamp = (29800 + i * 5 / 2) % 30000;
    frame.start_angle = (i % 40) * 900;
    frame.end_angle = frame.start_angle + 825;
    frame.crc8 = ldlidar::CalCRC8(reinterpret_cast<const uint8_t *>(&frame), sizeof(frame) - 1);
    sdk.CommReadCallback(reinterpret_cast<const char *>(&frame), sizeof(frame));
    ldlidar::Points2D sweep;
    if (!sdk.GetLaserScanData(sweep)) {
      continue;
    }
    ASSERT_EQ(sweep.size(), 480u);
    EXPECT_EQ(sweep.back().stamp, now - 2500013);
    for (const auto & point : sweep) {
      ASSERT_GT(point.stamp, previous);
      if (previous) {
        EXPECT_NEAR(static_cast<double>(point.stamp - previous), 2500013. / 12., 1.);
      }
      previous = point.stamp;
    }
    ++turns;
  }
  EXPECT_EQ(turns, 9);
}
}  // namespace
