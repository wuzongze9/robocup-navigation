// RoboCup overlay, GPL-3.0-or-later, matching the parent driver.
#pragma once
#include "lslidar_driver/safe_scan_index.h"
#include <vector>
#include <limits>
#include <cmath>
namespace lslidar_driver {
constexpr int kN10PScanBins = 720;
inline void insert_nearest_return(std::vector<float>& ranges, std::vector<float>& intensities,
                                  double degree, double distance, double intensity,
                                  double minimum, double maximum) {
  if (ranges.size() != intensities.size() || !std::isfinite(distance) ||
      distance <= 0 || distance < minimum || distance > maximum) return;
  const int bin = safe_scan_index(degree, static_cast<int>(ranges.size()));
  if (bin < 0 || distance >= ranges[bin]) return;
  ranges[bin] = static_cast<float>(distance);
  intensities[bin] = std::isfinite(intensity) ? static_cast<float>(intensity) : 0.f;
}
}  // namespace lslidar_driver
