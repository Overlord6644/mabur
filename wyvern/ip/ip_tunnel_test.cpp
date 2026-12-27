// ip_tunnel_test               two ends on a bad radio in memory
// ip_tunnel_test <spec> <drone|ground> <our port> <their port> [loss in %]
//                              one end with a real interface, the radio being
//                              UDP on 127.0.0.1 (ip_tunnel_test.sh)
#include <arpa/inet.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

#include "ip_tunnel.h"

using mabur::rc::TagCtx;
using wyvern::Arm;
using wyvern::IpTunnel;
using Bytes = std::vector<uint8_t>;

static int fails;
static void check(bool ok, const char* what) {
  std::printf("%s %s\n", ok ? "ok   " : "FAIL ", what);
  fails += !ok;
}

static const mabur::LinkKey kKey = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16};

static Bytes packet(uint16_t port, size_t len, uint8_t mark) {
  Bytes p(len, mark);
  p[0] = 0x45;
  p[2] = static_cast<uint8_t>(len >> 8);
  p[3] = static_cast<uint8_t>(len);
  p[6] = p[7] = 0;
  p[9] = 17;
  p[20] = p[22] = static_cast<uint8_t>(port >> 8);
  p[21] = p[23] = static_cast<uint8_t>(port);
  return p;
}

struct End {
  int sys[2];   // [0]: where the system would be
  IpTunnel t;
  End(uint8_t sends, const mabur::LinkKey& key = kKey) : t(key, sends) {
    if (socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, sys)) std::abort();
    t.adopt(sys[1]);
  }
  ~End() { close(sys[0]); }
  void say(const Bytes& p) { (void)!write(sys[0], p.data(), p.size()); }
  std::vector<Bytes> heard() {
    std::vector<Bytes> out;
    uint8_t b[2048];
    ssize_t n;
    while ((n = read(sys[0], b, sizeof(b))) > 0) out.emplace_back(b, b + n);
    return out;
  }
};

static int in_memory() {
  const TagCtx s{11, 22, 0}, none{};
  End drone(wyvern::kIpFromDrone), ground(wyvern::kIpToDrone);
  std::vector<Bytes> air;
  const auto send = [&](Bytes f) { air.push_back(std::move(f)); };
  uint64_t now = 1000000;
  const auto run = [&](End& e, Arm arm, int ms, const TagCtx& c) {
    air.clear();
    size_t bytes = 0;
    for (int i = 0; i < ms; i += 5) {
      const size_t from = air.size();
      e.t.poll(c, arm, now += 5000, 2, send);
      for (size_t k = from; k < air.size(); ++k) bytes += air[k].size();
    }
    return bytes;
  };

  ground.say(packet(22, 60, 'a'));
  ground.say(packet(22, 1280, 'b'));
  run(ground, Arm::Disarmed, 50, s);
  check(air.size() == 2 && mabur::rc::frame_type(air[0].data(), air[0].size()) == wyvern::kIpToDrone,
        "it travels as a control frame of its own type");
  auto got = [&](End& e, const TagCtx& c, bool fcs = false) {
    for (auto f : air) {
      if (fcs) f.insert(f.end(), {9, 9, 9, 9});
      e.t.on_frame(c, f.data(), f.size());
    }
    return e.heard();
  };
  const auto in = got(drone, s, true);
  check(in.size() == 2 && in[0] == packet(22, 60, 'a') && in[1] == packet(22, 1280, 'b'),
        "and comes out the same, with the FCS behind it too");
  check(got(drone, s).empty() && drone.t.stats().refused == 2, "the second card's copy is not taken twice");
  check(got(ground, s).empty() && ground.t.stats().refused == 0, "our own frame, heard by our other card, is ignored");

  // out of order, replayed later, another session, another key, damaged
  for (int i = 0; i < 6; ++i) { ground.say(packet(22, 1000, static_cast<uint8_t>(i))); }
  run(ground, Arm::Disarmed, 200, s);
  const auto kept = air;
  std::swap(air[1], air[4]);
  check(air.size() == 6 && got(drone, s).size() == 6, "frames that overtake each other all arrive");
  air = kept;
  check(got(drone, s).empty(), "a recording of them does nothing");
  check(got(drone, TagCtx{11, 23, 0}).empty(), "nor in another session");
  End other(wyvern::kIpFromDrone, mabur::LinkKey{9});
  check(got(other, s).empty() && other.t.stats().refused == 6, "nor with another key");
  std::mt19937 r(1);
  End fuzz(wyvern::kIpFromDrone);
  for (int i = 0; i < 20000; ++i) {
    Bytes f = kept[i % 6];
    if (i & 1) f.resize(r() % f.size());
    for (int k = r() % 4; k-- >= 0 && !f.empty();) f[r() % f.size()] ^= static_cast<uint8_t>(1 + r() % 255);
    fuzz.t.on_frame(s, f.data(), f.size());
  }
  check(fuzz.heard().empty(), "20000 damaged frames: none gets through");

  // the link away for a moment, then the same session: every frame still arrives
  for (int i = 0; i < 300; ++i) {
    ground.say(packet(22, 1000, static_cast<uint8_t>(i)));
    run(ground, Arm::Disarmed, 20, s);
    got(drone, s);
  }
  run(ground, Arm::Disarmed, 1500, none);
  size_t after = 0;
  for (int i = 0; i < 10; ++i) {
    ground.say(packet(22, 1000, static_cast<uint8_t>(i)));
    run(ground, Arm::Disarmed, 20, s);
    after += got(drone, s).size();
  }
  check(after == 10, "after a short gap the same session goes on");

  // limits: a copy that wants everything, telemetry beside it
  const auto flood = [&](Arm arm) {
    size_t bytes = 0, tele = 0, sent = 0;
    drone.t.poll(none, arm, now += 5000, 0, send);     // forget what waited
    for (int i = 0; i < 400; ++i) {                    // 2 s
      for (int k = 0; k < 4; ++k) drone.say(packet(22, 1280, 1));   // 1 MB/s
      if (i % 20 == 0) { drone.say(packet(14570, 200, 2)); ++sent; }
      air.clear();
      drone.t.poll(s, arm, now += 5000, 2, send);
      for (auto& f : air) {
        const bool t = f[10 + 9] == 17 && f[10 + 20] == (14570 >> 8);
        if (t) ++tele; else bytes += f.size();
      }
    }
    std::printf("      %zu bytes/s, telemetry %zu of %zu\n", bytes / 2, tele, sent);
    return std::pair<size_t, bool>{bytes / 2, tele == sent};
  };
  const auto x = flood(Arm::Transfer);
  check(x.first > 330000 && x.first < 365000 && x.second, "a file copy on the ground: 350 kB/s, all the telemetry");
  const auto g = flood(Arm::Disarmed), a = flood(Arm::Armed), u = flood(Arm::Unknown);
  check(g.first > 110000 && g.first < 125000 && g.second, "on the ground: 120 kB/s, all the telemetry");
  check(a.first < 15000 && a.first > 11000 && a.second, "armed: 12 kB/s, all the telemetry");
  check(u.first > 11000 && u.first < 15000 && u.second, "nobody knows whether it is armed: as if it were");
  run(drone, Arm::Disarmed, 1000, s);
  for (int i = 0; i < 6; ++i) drone.say(packet(14570, 200, 3));
  run(drone, Arm::Armed, 10, s);
  check(air.size() == 1, "small packets share a frame");
  Bytes tail = packet(22, 500, 7);     // the second part of a cut datagram: no ports in it
  tail[7] = 150;
  drone.say(packet(22, 1280, 1));
  drone.say(tail);
  run(drone, Arm::Disarmed, 10, s);
  check(air.size() == 2 && air[0].size() < 600, "the rest of a large datagram keeps telemetry's place");
  for (int i = 0; i < 9; ++i) drone.say(packet(22, 100, 4));
  run(drone, Arm::Disarmed, 50, none);
  check(air.empty(), "not linked: nothing is sent");
  run(drone, Arm::Disarmed, 50, s);
  check(air.empty(), "and nothing old when it links again");
  std::string why;
  IpTunnel open_key(mabur::kDefaultLinkKey, wyvern::kIpToDrone);
  check(!open_key.open("10.5.0.1/10.5.0.10", &why) && why.find("public default key") != std::string::npos,
        "it does not open with the public default key");
  std::printf("ip_tunnel: %s\n", fails ? "FAILED" : "ok");
  return fails != 0;
}

int main(int argc, char** argv) {
  if (argc < 5) return in_memory();
  const bool drone = !std::strcmp(argv[2], "drone");
  IpTunnel t(kKey, drone ? wyvern::kIpFromDrone : wyvern::kIpToDrone);
  sockaddr_in us{}, them{};
  us.sin_family = them.sin_family = AF_INET;
  us.sin_addr.s_addr = them.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  us.sin_port = htons(static_cast<uint16_t>(std::atoi(argv[3])));
  them.sin_port = htons(static_cast<uint16_t>(std::atoi(argv[4])));
  const int loss = argc > 5 ? std::atoi(argv[5]) : 0;
  // the "radio" first: ip_tunnel_test.sh then moves the interface elsewhere
  const int radio = socket(AF_INET, SOCK_DGRAM | SOCK_NONBLOCK, 0);
  std::string why;
  if (bind(radio, reinterpret_cast<sockaddr*>(&us), sizeof(us)) ||
      !t.open(argv[1], &why, drone ? "ipt-drone" : "ipt-ground")) {
    std::printf("cannot: %s\n", why.c_str());
    return 1;
  }
  std::puts("up");
  std::fflush(stdout);
  std::mt19937 r(7);
  const TagCtx s{11, 22, 0};
  for (;;) {
    pollfd p[2] = {{radio, POLLIN, 0}, {t.fd(), POLLIN, 0}};
    ::poll(p, 2, t.waiting() ? 5 : 100);
    uint8_t b[2048];
    ssize_t n;
    while ((n = recv(radio, b, sizeof(b), 0)) > 0) t.on_frame(s, b, static_cast<size_t>(n));
    const uint64_t now = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    t.poll(s, Arm::Disarmed, now, 2, [&](Bytes f) {
      if (static_cast<int>(r() % 100) >= loss)
        sendto(radio, f.data(), f.size(), 0, reinterpret_cast<sockaddr*>(&them), sizeof(them));
    });
  }
}
