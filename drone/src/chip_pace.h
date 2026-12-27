#pragma once
// Wyvern: how much video may stand in the radio chip's own queue. It takes 1745
// pages of 128 bytes, about 145 packets: 0.3 s of air at mcs 0, over 1 s with four
// repeats each. Nothing sees that queue and nothing can be taken back from it (up to
// 0.9 s of delay, flown 2026-12-27). So packets wait in TxQueue instead, where old
// ones are dropped and resends go first, until the chip is down to a few ms.
#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace mabur {

class ChipPace {
 public:
  static constexpr int kPage = 128, kDesc = 64;   // each packet: descriptor and radiotap besides
  static constexpr int kOwn = 64;                 // the queue's own pages: full before a shared one is used
  static constexpr uint64_t kStuckUs = 100000;    // no page freed for so long: do not hold ...
  static constexpr uint64_t kLetUs = 1000000;     // ... for this long
  static constexpr int kMaxFails = 3;             // no reading so often in a row: no holding for kLetUs either

  // shared pages that `ms` of air at this speed may use
  static int allowed(double mbps, int ms) {
    return std::max(0, static_cast<int>(mbps * 1000.0 / 8.0 * ms / kPage) - kOwn);
  }

  void handed(size_t bytes) { upper_ += static_cast<int>((bytes + kDesc + kPage - 1) / kPage); }

  // read(used, total) gives the shared pages in use; false: no reading. Asked only
  // when what was handed over since the last one could be too much.
  template <class Read>
  bool room(int allowed, uint64_t now_us, Read read) {
    if (now_us < let_until_us_ || upper_ <= allowed) return true;
    int used = 0;
    if (!read(used)) {
      upper_ = 0;
      holding_ = false;
      if (++fails_ >= kMaxFails) { fails_ = 0; ++blind_; let_until_us_ = now_us + kLetUs; }
      return true;
    }
    fails_ = 0;
    if (used < last_used_ || !holding_) since_us_ = now_us;
    last_used_ = upper_ = used;
    holding_ = used > allowed;
    if (holding_ && now_us - since_us_ >= kStuckUs) {
      let_until_us_ = now_us + kLetUs;
      holding_ = false;
      ++stuck_;
      return true;
    }
    held_ += holding_;
    return !holding_;
  }

  uint64_t held() const { return held_; }
  uint64_t stuck() const { return stuck_; }
  uint64_t blind() const { return blind_; }  // times it went without readings

 private:
  int upper_ = 0, last_used_ = 0, fails_ = 0;
  bool holding_ = false;
  uint64_t since_us_ = 0, let_until_us_ = 0, held_ = 0, stuck_ = 0, blind_ = 0;
};

}  // namespace mabur
