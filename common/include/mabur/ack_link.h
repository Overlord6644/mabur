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
