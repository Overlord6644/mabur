#pragma once
// Wyvern: lost packets sent again by the radio chip itself, as Wi-Fi does.
// The ground's radio acknowledges each video packet addressed to it within
// microseconds, and the camera's sends a packet again, by itself, up to a limit,
// until it hears that. Broadcast packets are never acknowledged: that is how a
// packet is left out. The FEC and the software NACK stay as they are behind it.
//
// Only a ground that says it acknowledges gets such packets: without an answer
// each one would go out 1 + retries times. The ground says so in the header of
// its own packets, which both older sides ignore. One radio may acknowledge.
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace wyvern {

// mabur's address 57:42:75:05:d6:00 is a group address; an acknowledged packet
// needs plain ones on both ends.
inline constexpr uint8_t kAckGround[6] = {0x56, 0x42, 0x75, 0x05, 0xd6, 0x01};
inline constexpr uint8_t kAckCamera[6] = {0x56, 0x42, 0x75, 0x05, 0xd6, 0x02};
inline constexpr size_t kAckMarkAt = 21;  // last byte of address 3
inline constexpr uint8_t kAckMark = 0x01; // 0x00 without

// ground: address 3 of its own packets
inline void ack_mark(uint8_t* dot11, bool armed) { dot11[kAckMarkAt] = armed ? kAckMark : 0x00; }
// camera: what a received ground packet says
inline bool ack_marked(const uint8_t* dot11, size_t len) {
  return len > kAckMarkAt && dot11[kAckMarkAt] == kAckMark;
}
inline bool ack_from_camera(const uint8_t* dot11, size_t len) {
  return len >= 16 && std::memcmp(dot11 + 10, kAckCamera, 6) == 0;
}

// ground: a camera that does not hear the answers sends every packet 1 + retries
// times and blocks the air (armed, 2026-12-27: 700 ms). Packets that came twice
// show it: then no more answers for a while, longer each time.
class AckGuard {
 public:
  static constexpr int kPackets = 400;         // judged by so many: one group (A-MPDU)
                                               // missed four times is 128 of them, and no reason
  static constexpr int kTwicePct = 50;         // so many of them extra copies: not heard (64-80 seen)
  static constexpr uint64_t kPauseUs = 5000000, kPauseMaxUs = 80000000;
  static constexpr uint64_t kGoodUs = 30000000;  // this long without: forgiven

  // whether to answer now; asked for each of the ground's own packets
  bool on(uint64_t now_us) const { return now_us >= off_until_us_.load(std::memory_order_relaxed); }
  // each packet that asked for an answer; the receive thread. True: just gave up
  bool packet(bool twice, uint64_t now_us) {
    if (!on(now_us)) { n_ = twice_ = 0; return false; }  // the last ones, still on their way
    ++n_; twice_ += twice;
    if (n_ < kPackets) return false;
    const bool bad = twice_ * 100 >= n_ * kTwicePct;
    n_ = twice_ = 0;
    if (!bad) {
      if (now_us - off_until_us_.load(std::memory_order_relaxed) >= kGoodUs) pause_us_ = kPauseUs;
      return false;
    }
    off_until_us_.store(now_us + pause_us_, std::memory_order_relaxed);
    pause_us_ = pause_us_ * 2 < kPauseMaxUs ? pause_us_ * 2 : kPauseMaxUs;
    ++gave_up_;
    return true;
  }
  uint64_t gave_up() const { return gave_up_; }

 private:
  std::atomic<uint64_t> off_until_us_{0};
  uint64_t pause_us_ = kPauseUs, gave_up_ = 0;
  int n_ = 0, twice_ = 0;
};

// ground: near by, its answer is so strong that the camera's receiver, just out of
// sending, cannot take it (at -30 dBm 80 % were missed, at -41 dBm 1 %, 2026-12-27),
// while longer packets still come through. So less power while the camera is near,
// judged by how strong the camera comes in; full power as soon as that falls, or
// when nothing is heard.
class AckPower {
 public:
  static constexpr int kNearQdb = -48;                 // -12 dB
  static constexpr double kNear = 56, kFar = 51;       // chip's figure, dBm + 110
  static constexpr uint64_t kSilenceUs = 200000;
  // Weak: the slowest speeds, whose air is full already. Repeats there pile the
  // pictures up in the camera (0.5 to 0.8 s behind, flown 2026-12-27); the FEC
  // is at its most there. No answers under kWeak, again from kStrong.
  static constexpr double kWeak = 42, kStrong = 46;

  void heard(int rssi, uint64_t now_us) {              // the receive thread
    const double e = ema_.load(std::memory_order_relaxed);
    // down at once, up slowly: a fall must bring the power back
    ema_.store(e <= 0 || rssi < e ? (e <= 0 ? rssi : e + (rssi - e) * 0.3) : e + (rssi - e) * 0.02,
               std::memory_order_relaxed);
    at_us_.store(now_us, std::memory_order_relaxed);
  }
  // the offset to set, in quarter dB; asked for each of the ground's own packets
  int want(uint64_t now_us) {
    const double e = ema_.load(std::memory_order_relaxed);
    if (now_us - at_us_.load(std::memory_order_relaxed) > kSilenceUs || e < kFar) near_ = false;
    else if (e >= kNear) near_ = true;
    return near_ ? kNearQdb : 0;
  }
  // whether the signal has room for repeats; the sending thread, as want()
  bool room(uint64_t now_us) {
    const double e = ema_.load(std::memory_order_relaxed);
    if (now_us - at_us_.load(std::memory_order_relaxed) > kSilenceUs || e < kWeak) room_ = false;
    else if (e >= kStrong) room_ = true;
    return room_;
  }

 private:
  std::atomic<double> ema_{0};
  std::atomic<uint64_t> at_us_{0};
  bool near_ = false, room_ = false;
};

// camera: which packets to have acknowledged. heard(): the receive thread;
// want(): the sending thread.
class AckLink {
 public:
  // no word from the ground for this long: nobody is there to acknowledge
  static constexpr uint64_t kSilenceUs = 500000;

  void heard(bool marked, uint64_t now_us) {
    until_us_.store(marked ? now_us + kSilenceUs : 0, std::memory_order_relaxed);
  }
  // waited_us: how long the oldest packet of the batch stood in the queue. Past
  // max_wait_us the air has no room for repeats: once each, FEC does the rest,
  // and the losses the ground then sees take the speed down.
  bool want(uint64_t waited_us, uint64_t max_wait_us, uint64_t now_us) {
    if (now_us >= until_us_.load(std::memory_order_relaxed)) return false;
    if (waited_us > max_wait_us) { late_.fetch_add(1, std::memory_order_relaxed); return false; }
    return true;
  }
  uint64_t late() const { return late_.load(std::memory_order_relaxed); }

 private:
  std::atomic<uint64_t> until_us_{0};
  std::atomic<uint64_t> late_{0};
};

}  // namespace wyvern
