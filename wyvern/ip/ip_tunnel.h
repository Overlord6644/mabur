#pragma once
// IP between the camera and the ground, inside mabur's own radio link: SSH,
// file copies, and Wyvern's telemetry. mabur drives the radio itself, so
// there is no Wi-Fi network under it to do that.
//
// Each end has a TUN interface. What the system sends into it leaves as RC
// frames of a type of its own (0x70 to the drone, 0x71 from it), and what
// comes in goes back to the system. Off unless WYVERN_IP is set, for example
// WYVERN_IP=10.5.0.10/10.5.0.1 (ours/theirs) in maburd's environment.
//
//   "RC" | ver | type | u32 counter | u16 len | IPv4 packets, whole ones | tag[8] | crc16
//
// The tag is SipHash under the link key and the session's nonces, as on every
// control frame; an old counter is refused. It proves who sent, it hides
// nothing: SSH does that itself, the telemetry is readable. The compiled-in
// default key is public, so the tunnel does not open with it.
//
// The video comes first. Telemetry (UDP port 14570) has a queue of its own;
// everything else waits behind it and has a low limit while the craft is
// armed, or when nobody knows. What does not fit is dropped: TCP slows down.
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "mabur/link_key.h"
#include "mabur/rc_proto.h"

namespace wyvern {

constexpr uint8_t kIpToDrone = 0x70;
constexpr uint8_t kIpFromDrone = 0x71;
constexpr size_t kIpMtu = 1280;
constexpr size_t kIpHead = 10;
constexpr uint16_t kTelemetryPort = 14570;

inline bool is_ip_frame(int rc_type) { return rc_type == kIpToDrone || rc_type == kIpFromDrone; }

// Transfer: whoever copies files says the craft stands on the ground, armed or not.
enum class Arm : uint8_t { Unknown, Disarmed, Armed, Transfer };

struct IpLimits {                 // bytes per second on the air
  uint32_t telemetry = 40000;
  uint32_t flying = 12000;        // the rest: armed, or not known
  uint32_t ground = 120000;       // the rest: disarmed
  uint32_t transfer = 350000;     // the rest: a file copy on the ground
};

struct IpStats {
  uint64_t tx_frames = 0, tx_packets = 0, rx_frames = 0, rx_packets = 0,
           dropped = 0,           // over the limit
           refused = 0,           // wrong tag, old counter, not IPv4
           broken = 0;            // CRC, length
};

// What the core of maburgs sees of it (gs_core.cpp also runs in a browser,
// where there is none).
class IpPort {
 public:
  using Send = std::function<void(std::vector<uint8_t> frame)>;
  virtual ~IpPort() = default;
  // A received frame of is_ip_frame()'s types.
  virtual void on_frame(const mabur::rc::TagCtx& session, const uint8_t* body, size_t len) = 0;
  // Reads what the system wants to send, and sends at most max_frames of it.
  // session.vtx_nonce 0: not linked, it is dropped.
  virtual void poll(const mabur::rc::TagCtx& session, Arm arm, uint64_t now_us, int max_frames,
                    const Send& send) = 0;
};

// on_frame() and poll() may run on two threads: they share nothing but the
// key, the TUN's descriptor and the counters of stats().
class IpTunnel : public IpPort {
 public:
  // sends: the type of the frames this end sends.
  IpTunnel(const mabur::LinkKey& key, uint8_t sends, IpLimits limits = {});
  ~IpTunnel() override;
  IpTunnel(const IpTunnel&) = delete;
  IpTunnel& operator=(const IpTunnel&) = delete;

  // spec: "ours/theirs". False: *why says what is missing; the link itself
  // does not need the tunnel.
  bool open(const std::string& spec, std::string* why, const char* name = "mabur0");
  void adopt(int fd) { fd_ = fd; }   // tests: a datagram socket instead of a TUN
  int fd() const { return fd_; }

  void on_frame(const mabur::rc::TagCtx& session, const uint8_t* body, size_t len) override;
  void poll(const mabur::rc::TagCtx& session, Arm arm, uint64_t now_us, int max_frames,
            const Send& send) override;
  bool waiting() const { return !telemetry_.empty() || !rest_.empty(); }
  const IpStats& stats() const { return stats_; }

 private:
  using Queue = std::deque<std::vector<uint8_t>>;
  void read_system(const mabur::rc::TagCtx& session, uint32_t rate);
  std::vector<uint8_t> pack(const mabur::rc::TagCtx& session, const std::vector<uint8_t>& payload);
  bool fresh(const mabur::rc::TagCtx& session, uint32_t counter);

  mabur::LinkKey key_;
  uint8_t sends_;
  IpLimits limits_;
  int fd_ = -1;
  // sending
  Queue telemetry_, rest_;
  size_t rest_bytes_ = 0;
  double telemetry_may_ = 0, rest_may_ = 0;
  uint64_t last_us_ = 0;
  uint32_t counter_ = 0, sent_vrx_ = 0, sent_vtx_ = 0;
  // receiving: the highest counter of the pair, and which of the 64 up to it
  // came. Two cards hear the same frame, and frames may overtake each other.
  uint32_t pair_vrx_ = 0, pair_vtx_ = 0, high_ = 0;
  uint64_t seen_ = 0;
  IpStats stats_;
};

}  // namespace wyvern
