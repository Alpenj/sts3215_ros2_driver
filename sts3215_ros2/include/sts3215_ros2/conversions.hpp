#pragma once

#include <algorithm>
#include <cmath>

namespace sts3215_ros2 {

// STS3215: 4096 ticks per turn. Tick 2048 is taken as 0 rad. Per-joint calibration
// offsets (as LeRobot stores them) are not applied here.
constexpr int kTicksPerTurn = 4096;
constexpr int kCentreTick = 2048;

inline double ticks_to_rad(int ticks) {
  return static_cast<double>(ticks - kCentreTick) * 2.0 * M_PI / kTicksPerTurn;
}

inline int rad_to_ticks(double rad) {
  return kCentreTick + static_cast<int>(std::lround(rad * kTicksPerTurn / (2.0 * M_PI)));
}

struct Clamped {
  int ticks;
  bool clamped;
};

inline Clamped clamp_ticks(int ticks, int min_ticks, int max_ticks) {
  const int c = std::clamp(ticks, min_ticks, max_ticks);
  return {c, c != ticks};
}

}  // namespace sts3215_ros2
