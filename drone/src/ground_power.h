#pragma once
// Wyvern: less transmit power while disarmed. radio.power_db lifts the slow speeds by
// up to 12 dB for the distance; on the ground, without air over the camera, that is
// only heat. Only while the link is fast: a craft that lies far away keeps it all.
#include <algorithm>
#include <array>
#include <cstdint>

namespace mabur {

class GroundPower {
 public:
  static constexpr int kFastMcs = 2;         // this speed or more ...
  static constexpr uint64_t kSteadyMs = 3000;  // ... for so long

  // Is the power cut now? Back at once on arming, or when the link slows down.
  bool step(bool disarmed, int mcs, uint64_t now_ms) {
    if (!disarmed || mcs < kFastMcs) { waiting_ = cut_ = false; return false; }
    if (!waiting_) { waiting_ = true; since_ = now_ms; }
    if (now_ms - since_ >= kSteadyMs) cut_ = true;
    return cut_;
  }

  // Not under the chip's own table, unless it was asked for in flight too.
  static std::array<double, 8> less(std::array<double, 8> db, double cut) {
    for (double& p : db) p = std::min(p, std::max(0.0, p - cut));
    return db;
  }

 private:
  bool waiting_ = false, cut_ = false;
  uint64_t since_ = 0;
};

}  // namespace mabur
