// RoboCup overlay fix, 2026-11-30. GPL-3.0-or-later, matching parent driver.
#pragma once
#include <cmath>
namespace lslidar_driver {
inline int safe_scan_index(double degree, int count) {
  if (count <= 0 || !std::isfinite(degree)) return -1;
  double angle = std::fmod(360.0 - degree, 360.0);
  if (angle < 0) angle += 360.0;
  return static_cast<int>(std::lround(angle * count / 360.0)) % count;
}
}
