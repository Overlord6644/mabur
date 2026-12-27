#include "cam.h"

#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace wyvern {
namespace {

bool number(const std::string& t, double lo, double hi, double* out) {
  char* end = nullptr;
  const double v = std::strtod(t.c_str(), &end);
  if (t.empty() || *end || !std::isfinite(v) || v < lo || v > hi) return false;
  *out = v;
  return true;
}

bool whole(const std::string& t, int lo, int hi, int* out) {
  double v;
  if (!number(t, lo, hi, &v) || v != std::floor(v)) return false;
  *out = static_cast<int>(v);
  return true;
}

bool yes_no(const std::string& t, bool* out) {
  if (t != "true" && t != "false" && t != "1" && t != "0") return false;
  *out = t == "true" || t == "1";
  return true;
}

std::string trim(const std::string& t) {
  const size_t a = t.find_first_not_of(" \t\r\n"), b = t.find_last_not_of(" \t\r\n");
  return a == std::string::npos ? "" : t.substr(a, b - a + 1);
}

// The one list of our file: read and written through it.
template <class F>
bool each(CamSettings& s, F f) {
  return f("shutter_max_us", s.shutter_max_us, 0, 33000) | f("noise", s.noise, 0, 7) |
         f("ai", s.ai) | f("ai_conf", s.ai_conf) | f("ai_iou", s.ai_iou) |
         f("ai_plugin", s.ai_plugin) | f("ai_model", s.ai_model) |
         f("ai_firmware", s.ai_firmware) | f("ai_width", s.ai_width, 64, 1920) |
         f("ai_height", s.ai_height, 64, 1088) | f("ai_interval", s.ai_interval, 1, 100) |
         f("ai_model_id", s.ai_model_id, 0, 65535) | f("heat", s.heat, 0, 120);
}

struct Reader {
  const std::string &key, &value;
  bool ok = false;
  bool operator()(const char* k, int& v, int lo, int hi) {
    if (key != k) return false;
    ok = whole(value, lo, hi, &v);
    return true;
  }
  bool operator()(const char* k, bool& v) {
    if (key != k) return false;
    ok = yes_no(value, &v);
    return true;
  }
  bool operator()(const char* k, double& v) {
    if (key != k) return false;
    ok = number(value, 0.01, 0.99, &v);
    return true;
  }
  bool operator()(const char* k, std::string& v) {
    if (key != k) return false;
    ok = !value.empty() && value.size() < 128;
    if (ok) v = value;
    return true;
  }
};

struct Writer {
  std::string text;
  void line(const char* k, const std::string& v) { text += std::string(k) + " = " + v + "\n"; }
  bool operator()(const char* k, int& v, int, int) { line(k, std::to_string(v)); return true; }
  bool operator()(const char* k, bool& v) { line(k, v ? "true" : "false"); return true; }
  bool operator()(const char* k, double& v) {
    char t[32];
    std::snprintf(t, sizeof t, "%.2f", v);
    line(k, t);
    return true;
  }
  bool operator()(const char* k, std::string& v) { line(k, v); return true; }
};

std::string yes(const std::string& key, const std::string& value) {
  return "{\"ok\":true,\"data\":{\"field\":\"" + key + "\",\"value\":" + value + "}}";
}

std::string no(const std::string& why) {
  return "{\"ok\":false,\"error\":{\"message\":\"" + why + "\"}}";
}

std::string text(bool b) { return b ? "true" : "false"; }

}  // namespace

CamSettings CamSettings::load(const std::string& path) {
  CamSettings s;
  std::FILE* f = std::fopen(path.c_str(), "r");
  if (!f) return s;
  char buf[256];
  while (std::fgets(buf, sizeof buf, f)) {
    std::string l = buf;
    l = trim(l.substr(0, l.find('#')));
    if (l.empty()) continue;
    const size_t eq = l.find('=');
    const std::string k = trim(l.substr(0, eq)), v = eq == std::string::npos ? "" : trim(l.substr(eq + 1));
    Reader r{k, v};
    if (!each(s, [&](const char* n, auto&&... a) { return r(n, a...); }) || !r.ok)
      std::fprintf(stderr, "wyvern cam: %s: not understood: %s\n", path.c_str(), l.c_str());
  }
  std::fclose(f);
  return s;
}

// Through a second file: after a power cut it is the old one or the new one.
bool CamSettings::save(const std::string& path) const {
  CamSettings copy = *this;
  Writer w;
  w.text = "# maburd's camera settings of ours (mabur wyvern/cam). Written by the menu.\n";
  each(copy, [&](const char* n, auto&&... a) { return w(n, a...); });
  const std::string tmp = path + ".new";
  std::FILE* f = std::fopen(tmp.c_str(), "w");
  if (!f) return false;
  bool ok = std::fputs(w.text.c_str(), f) >= 0 && !std::fflush(f) && !::fsync(::fileno(f));
  ok = !std::fclose(f) && ok;
  if (ok && !std::rename(tmp.c_str(), path.c_str())) return true;
  std::remove(tmp.c_str());
  return false;
}

int Heat::step(int c, int limit, uint64_t now_ms) {
  if (limit <= 0) return fps_ = 0;
  if (c < -100) return fps_;
  if (fps_ && c <= limit - 5) {
    if (!cooling_) cool_since_ = now_ms;
    cooling_ = true;
    if (now_ms - cool_since_ >= 5000) fps_ = 0;
    return fps_;
  }
  cooling_ = false;
  if (!fps_ && c < limit) return 0;
  const int over = c - limit;
  return fps_ = over >= 7 ? 5 : over >= 6 ? 10 : over >= 5 ? 20 : 30;
}

Cam::Cam(CamHost& host, std::string path)
    : host_(host), path_(std::move(path)), s_(CamSettings::load(path_)) {
  shutter_max_ = s_.shutter_max_us;
}

void Cam::start() {
  host_.hot(false);  // the last maburd may have ended hot
  host_.exposure(shutter_max_, 0, 0);
  ai(false);
}

// Never while hot, whatever the menu says; back by itself when cool.
void Cam::ai(bool asked) {
  CamSettings s = s_;
  if (heat_fps_) s.ai = false;
  host_.ai(s, asked);
}

void Cam::limits() {
  const int fps = !fps_ ? heat_fps_ : !heat_fps_ ? fps_ : std::min(fps_, heat_fps_);
  const int hot = heat_fps_ ? kHeatKbps : 0;
  // The sensor too, against heat above all: leaving pictures out only at the encoder
  // cools nothing, sensor and ISP run on (125 degrees on the ground, 2026-12-26, where
  // aalink, which slows the sensor, stayed at 92).
  host_.limits(fps, !kbps_ ? hot : !hot ? kbps_ : std::min(kbps_, hot), fps);
}

void Cam::tick(int celsius, uint64_t now_ms) {
  std::lock_guard<std::mutex> l(m_);
  int fps = heat_.step(celsius, s_.heat, now_ms);
  if (celsius >= -100) read_at_ = now_ms;
  // the thermometer gone while hot: still careful, but a rate one can fly with
  else if (fps && now_ms - read_at_ > 30000) fps = 30;
  if (fps == heat_fps_) return;
  std::fprintf(stderr, "wyvern cam: %d degrees: %s\n", celsius,
               fps ? ("at most " + std::to_string(fps) + " fps").c_str() : "cool again");
  const bool changed = !fps != !heat_fps_;
  heat_fps_ = fps;
  limits();
  if (!changed) return;
  host_.hot(fps != 0);
  if (s_.ai) ai(false);
}

bool Cam::save() {
  if (s_.save(path_)) return true;
  std::fprintf(stderr, "wyvern cam: %s cannot be written\n", path_.c_str());
  return false;
}

std::string Cam::get(const std::string& k) {
  const CamHost::Video v = host_.video();
  char t[32];
  if (k == "video0.fps") return yes(k, std::to_string(fps_ ? std::min(fps_, v.fps) : v.fps));
  if (k == "video0.bitrate") return yes(k, std::to_string(kbps_ ? std::min(kbps_, v.kbps_max) : v.kbps_max));
  if (k == "video0.size") return yes(k, "\"" + std::to_string(v.width) + "x" + std::to_string(v.height) + "\"");
  if (k == "image.mirror") return yes(k, text(v.mirror));
  if (k == "image.flip") return yes(k, text(v.flip));
  if (k == "isp.shutterMaxUs") return yes(k, std::to_string(shutter_max_));
  if (k == "isp.shutterMinUs") return yes(k, std::to_string(shutter_min_));
  if (k == "isp.gainMax") return yes(k, std::to_string(gain_max_));
  if (k == "isp.awbMode") return yes(k, "\"auto\"");
  if (k == "fpv.noiseLevel") return yes(k, std::to_string(s_.noise));
  if (k == "detect.enabled") return yes(k, text(s_.ai));
  if (k == "detect.confThresh") {
    std::snprintf(t, sizeof t, "%.2f", s_.ai_conf);
    return yes(k, t);
  }
  if (k == "wyvern.host") return yes(k, "\"mabur\"");
  if (k == "wyvern.pid") return yes(k, std::to_string(::getpid()));  // started again?
  if (k == "wyvern.heatFps") return yes(k, std::to_string(heat_fps_));
  return no("not in mabur: " + k);
}

std::string Cam::set(const std::string& k, const std::string& t, bool keep) {
  const auto bad = [&] { return no("not possible: " + k); };
  const auto done = [&](bool ok) { return ok ? get(k) : bad(); };
  const CamHost::Video v = host_.video();
  int n;
  bool b;

  if (k == "video0.fps") {
    if (!whole(t, 5, 120, &n)) return bad();
    if (keep) return done(host_.set_fps(n));
    fps_ = n < v.fps ? n : 0;  // the sensor's mode holds: only slower
    limits();
    return get(k);
  }
  if (k == "video0.bitrate") {  // the highest: mabur's own loop decides under it
    if (!whole(t, 500, 100000, &n)) return bad();
    if (keep) {
      if (!host_.set_kbps_max(n)) return bad();
      if (kbps_ >= n) kbps_ = 0;  // the night's limit stays under the new one
    } else {
      kbps_ = n < v.kbps_max ? n : 0;
    }
    limits();
    return get(k);
  }
  if (k == "isp.shutterMaxUs" || k == "isp.shutterMinUs" || k == "isp.gainMax") {
    if (!whole(t, 0, 1000000, &n)) return bad();
    if (keep && (k != "isp.shutterMaxUs" || n > 33000)) return bad();
    (k == "isp.shutterMaxUs" ? shutter_max_ : k == "isp.gainMax" ? gain_max_ : shutter_min_) = n;
    host_.exposure(shutter_max_, shutter_min_, gain_max_);
    if (!keep) return get(k);
    s_.shutter_max_us = n;
    return done(save());
  }
  if (k == "isp.awbMode") return t == "auto" ? get(k) : bad();
  if (k == "radio.power") {  // quarter dB over the chip's own table; 0 is not mabur.toml's power_db
    if (keep || !whole(t, -40, 48, &n) || !host_.power(n)) return bad();
    return yes(k, t);
  }
  if (k == "detect.enabled") {
    if (!yes_no(t, &b)) return bad();
    s_.ai = b;
    ai(true);
    return done(!keep || save());
  }
  if (k == "detect.confThresh") {
    double c;
    if (!number(t, 0.05, 0.95, &c)) return bad();
    s_.ai_conf = c;
    if (s_.ai) ai(false);
    return done(!keep || save());
  }
  // these restart the picture: never by the way
  if (!keep) return bad();
  if (k == "image.mirror") return done(yes_no(t, &b) && (b == v.mirror || host_.set_mirror(b)));
  if (k == "image.flip") return done(yes_no(t, &b) && (b == v.flip || host_.set_flip(b)));
  if (k == "fpv.noiseLevel") {
    if (!whole(t, 0, 7, &n)) return bad();
    if (n == s_.noise) return get(k);
    const int was = s_.noise;
    s_.noise = n;
    if (!host_.noise(n)) {
      s_.noise = was;
      return bad();
    }
    return done(save());
  }
  return no("not in mabur: " + k);
}

std::string Cam::answer(const std::string& line) {
  static const std::string kStart = "GET /api/v1/";
  if (line.compare(0, 17, "GET /request/idr ") == 0) {
    host_.keyframe();
    return "{\"ok\":true}";
  }
  if (line.compare(0, kStart.size(), kStart) != 0) return no("not understood");
  const std::string path = line.substr(kStart.size(), line.find(' ', kStart.size()) - kStart.size());
  const size_t q = path.find('?');
  const std::string verb = path.substr(0, q), arg = q == std::string::npos ? "" : path.substr(q + 1);
  // it goes back into the JSON, and into file names
  for (unsigned char c : arg)
    if (!std::isalnum(c) && !std::strchr("._-/=", c)) return no("not understood");
  const size_t eq = arg.find('=');
  std::lock_guard<std::mutex> l(m_);
  if (verb == "version") return "{\"ok\":true,\"data\":{\"app\":\"maburd\"}}";
  if (verb == "get" && !arg.empty()) return get(arg);
  if ((verb == "set" || verb == "live/set") && eq != std::string::npos)
    return set(arg.substr(0, eq), arg.substr(eq + 1), verb == "set");
  return no("not in mabur: " + verb);
}

}  // namespace wyvern
