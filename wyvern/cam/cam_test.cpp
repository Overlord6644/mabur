// cam.h against a camera that only remembers. With arguments it is that camera
// on a port, for wyvern's own tests: cam_test serve <port> <settings file>.
#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "cam.h"

using namespace wyvern;

struct Fake : CamHost {
  Video v{90, 1920, 1080, 24000, false, false};
  int fps = -1, kbps = -1, smax = -1, smin = -1, gain = -1, noise_now = 0, ai_calls = 0, restarts = 0;
  bool works = true, hot_now = false, asked = false;
  CamSettings ai_now;
  std::string log;
  Video video() override { return v; }
  bool set_fps(int f) override { if (works) { v.fps = f; ++restarts; } return works; }
  bool set_kbps_max(int k) override { if (works) v.kbps_max = k; return works; }
  bool set_mirror(bool b) override { if (works) { v.mirror = b; ++restarts; } return works; }
  bool set_flip(bool b) override { if (works) { v.flip = b; ++restarts; } return works; }
  int sensor = -1;
  void limits(int f, int k, int s) override { fps = f; kbps = k; sensor = s; std::printf("limits %d %d %d\n", f, k, s); }
  void exposure(int a, int i, int g) override { smax = a; smin = i; gain = g; std::printf("exposure %d %d %d\n", a, i, g); }
  int power_q = 0;
  bool power(int q) override { if (works) power_q = q; return works; }
  bool noise(int l) override { if (works) { noise_now = l; ++restarts; } return works; }
  void ai(const CamSettings& s, bool a) override { ai_now = s; asked = a; ++ai_calls; }
  int hot_calls = 0, keyframes = 0;
  void hot(bool b) override { hot_now = b; ++hot_calls; }
  void keyframe() override { ++keyframes; }
};

static int fails;
static void check(bool ok, const char* what) {
  std::printf("%s  cam: %s\n", ok ? "ok  " : "FAIL", what);
  fails += !ok;
}

static bool has(const std::string& s, const char* t) { return s.find(t) != std::string::npos; }

static int serve(int port, const char* path) {
  Fake f;
  Cam cam(f, path);
  setvbuf(stdout, nullptr, _IOLBF, 0);
  cam.start();
  sockaddr_in a{};
  a.sin_family = AF_INET; a.sin_port = htons(port); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  int fd = socket(AF_INET, SOCK_STREAM, 0), one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
  if (bind(fd, (sockaddr*)&a, sizeof a) || listen(fd, 8)) return 1;
  for (int c; (c = accept(fd, nullptr, nullptr)) >= 0; close(c)) {
    char b[1024];
    ssize_t n = recv(c, b, sizeof b, 0);
    std::string r(b, n > 0 ? n : 0);
    r = r.substr(0, r.find("\r\n"));
    const std::string body = cam.answer(r);
    if (!has(r, "/get?")) std::printf("%s %s\n", has(body, "\"ok\":true") ? "yes" : "no", r.c_str());
    const std::string o = "HTTP/1.0 200 OK\r\n\r\n" + body;
    (void)!send(c, o.data(), o.size(), MSG_NOSIGNAL);
  }
  return 0;
}

int main(int argc, char** argv) {
  if (argc == 4 && !std::strcmp(argv[1], "serve")) return serve(std::atoi(argv[2]), argv[3]);
  char path[] = "/tmp/cam_test.XXXXXX";
  close(mkstemp(path));
  const auto file = [&] { std::ifstream i(path); std::stringstream s; s << i.rdbuf(); return s.str(); };
  Fake f;
  {
    Cam c(f, path);
    c.start();
    check(f.ai_calls == 1 && f.ai_now.ai && !f.asked && f.smax == 0, "nothing set: AI on, exposure free");
    const auto ask = [&](const std::string& p) { return c.answer("GET /api/v1/" + p + " HTTP/1.0"); };
    const auto yes = [&](const std::string& p) { return has(ask(p), "\"ok\":true"); };

    check(f.hot_calls == 1 && !f.hot_now, "a heat warning of the last maburd is taken back");
    check(has(c.answer("GET /request/idr HTTP/1.0"), "true") && f.keyframes == 1, "a keyframe for pcpilot");

    // the night mode's switch: slower and capped, then the day again
    check(yes("live/set?video0.bitrate=7000") && yes("live/set?video0.fps=30") && f.fps == 30 && f.kbps == 7000,
          "night: rate and bitrate limited");
    check(has(ask("get?video0.fps"), "\"value\":30") && has(ask("get?video0.bitrate"), "\"value\":7000"), "night: read back");
    check(yes("live/set?isp.shutterMaxUs=33333") && f.smax == 33333, "night: longer exposure");
    check(yes("live/set?video0.bitrate=24000") && yes("live/set?video0.fps=90") && f.fps == 0 && f.kbps == 0,
          "day: no limits left");
    check(file().empty() && f.restarts == 0, "live settings are not kept, and restart nothing");

    // heat goes under the night mode, not in its place
    yes("live/set?video0.fps=60");
    c.tick(94, 0);
    check(f.fps == 60 && !f.hot_now, "heat: 94 is not hot");
    c.tick(95, 1000);
    check(f.fps == 30 && f.kbps == kHeatKbps && f.sensor == 30 && f.hot_now, "heat: 95: 30 fps, the sensor too");
    c.tick(-128, 1500);
    check(f.fps == 30, "heat: no reading changes nothing");
    c.tick(100, 2000);
    const int at100 = f.fps;
    c.tick(101, 3000);
    const int at101 = f.fps;
    c.tick(103, 4000);
    check(at100 == 20 && at101 == 10 && f.fps == 10 && f.sensor == 10, "heat: 20, 10, never less, the sensor too");
    c.tick(90, 5000);
    c.tick(91, 8000);
    c.tick(90, 9000);
    c.tick(89, 13000);
    check(f.hot_now, "heat: not cool long enough");
    yes("live/set?video0.fps=30");
    c.tick(89, 14000);
    check(!f.hot_now && f.fps == 30 && f.kbps == 0, "heat: over, the night mode's rate is still there");
    yes("live/set?video0.fps=90");

    c.tick(103, 20000);
    c.tick(-128, 21000);
    check(f.fps == 10, "heat: one reading missed, still careful");
    c.tick(-128, 52000);
    check(f.fps == 30 && f.hot_now, "heat: no thermometer any more: 30, not 5 for ever");
    c.tick(80, 53000);
    c.tick(80, 59000);
    check(!f.hot_now && f.fps == 0 && f.sensor == 0, "heat: over again, the sensor back at its own rate");
    // the detector: off while hot, also when asked for, and back when cool
    const CamSettings was = f.ai_now;
    yes("live/set?detect.enabled=true");
    check(f.ai_now.ai, "AI on");
    c.tick(96, 60000);
    check(f.hot_now && !f.ai_now.ai && has(ask("get?detect.enabled"), "true"), "heat: AI off, the setting stays");
    yes("live/set?detect.enabled=true");
    check(!f.ai_now.ai, "heat: AI not to be had from the menu either");
    c.tick(80, 61000);
    c.tick(80, 67000);
    check(!f.hot_now && f.ai_now.ai && !f.asked, "heat: over, AI back");
    if (!was.ai) yes("live/set?detect.enabled=false");
    c.tick(96, 70000);
    c.tick(80, 71000);
    c.tick(80, 77000);
    check(f.ai_now.ai == was.ai, "heat does not turn an AI on that was off");
    yes("live/set?video0.bitrate=7000");
    check(yes("set?video0.bitrate=20000") && f.kbps == 7000 && f.v.kbps_max == 20000, "a new highest bitrate at night: the night's limit stays");
    check(yes("set?video0.bitrate=6000") && f.kbps == 0, "one under it takes its place");
    yes("set?video0.bitrate=24000");

    check(yes("live/set?radio.power=16") && f.power_q == 16 && !yes("live/set?radio.power=49") && !yes("set?radio.power=8") && f.power_q == 16,
          "power: live only, within its range");

    // the menu
    check(yes("set?video0.fps=60") && f.v.fps == 60 && yes("set?video0.bitrate=12000") && f.v.kbps_max == 12000, "menu: rate, bitrate");
    check(yes("set?image.flip=true") && f.v.flip && has(ask("get?image.flip"), "\"value\":true"), "menu: flip");
    int r = f.restarts;
    check(yes("set?image.flip=true") && yes("set?fpv.noiseLevel=0") && f.restarts == r, "menu: the same again restarts nothing");
    check(yes("set?fpv.noiseLevel=3") && f.noise_now == 3 && yes("set?isp.shutterMaxUs=8000") &&
              yes("set?detect.confThresh=0.55") && !f.asked && yes("set?detect.enabled=false") && f.asked && !f.ai_now.ai,
          "menu: noise, exposure, AI");
    check(has(file(), "noise = 3\n") && has(file(), "shutter_max_us = 8000\n") && has(file(), "ai_conf = 0.55\n") &&
              has(file(), "ai = false\n"), "menu: kept in our file");
    f.works = false;
    check(!yes("set?fpv.noiseLevel=5") && has(ask("get?fpv.noiseLevel"), "\"value\":3") && !yes("set?video0.fps=90"),
          "menu: refused by the camera is said, and the old value stays");
    f.works = true;
    bool refused = true;
    for (const char* p : {"live/set?image.flip=false", "live/set?fpv.noiseLevel=1", "set?video0.fps=0", "set?video0.fps=9x",
                          "set?video0.fps=", "set?video0.fps", "live/set?isp.gainMax=-1", "live/set?isp.sensorBin=/x",
                          "live/set?isp.awbMode=ct_manual", "iq/set?ae_ev_comp=1", "get?", "get?a\"b", "set?isp.shutterMaxUs=nan",
                          "set?detect.confThresh=2", "", "x"})
      if (yes(p)) { refused = false; std::printf("      accepted: %s\n", p); }
    check(refused && !has(c.answer(""), "\"ok\":true") && !has(c.answer("POST / HTTP/1.0"), "\"ok\":true"), "wrong ones are refused");
    check(yes("version") && has(ask("get?wyvern.host"), "\"mabur\""), "who answers");
  }
  {
    Fake g;
    Cam c(g, path);
    c.start();
    check(g.smax == 8000 && !g.ai_now.ai && g.ai_now.ai_conf == 0.55 && c.settings().noise == 3, "the next start has them");
  }
  { std::ofstream o(path); o << "noise = 9\nheat = 0 # off\nbroken\nai_width=416\n"; }
  {
    Fake g;
    Cam c(g, path);
    c.tick(120, 0);
    check(c.settings().noise == 0 && c.settings().ai_width == 416 && !g.hot_now, "a damaged file: its good lines count");
  }
  unlink(path);
  return fails != 0;
}
