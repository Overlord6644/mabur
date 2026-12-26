// The DPK (8822c-with-dpk.patch) on a pretended chip: it ends, puts every register back,
// also when any one access fails, and does not divide by zero on nonsense.
#include "Dpk8822c.h"
#include <map>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <vector>
using namespace jaguar3;
static int bad;
#define CHECK(c) do { if (!(c)) { ++bad; printf("FAIL %d: %s\n", __LINE__, #c); } } while (0)
struct Chip : Dpk8822cRegs {
  std::map<uint32_t, uint32_t> r, f[2], coex; unsigned seed = 1; int ops = 0, fail_at = -1, page = 0, waits = 0; bool answers = true; int mode = 0; bool sent = true;
  std::vector<uint32_t> tx;
  unsigned rnd() { return seed = seed * 1103515245u + 12345u, (seed >> 8) ^ (seed << 16); }
  void op() { if (ops++ == fail_at) { fail_at = -1; throw std::runtime_error("usb"); } }
  uint32_t key(uint16_t a) { return a >= 0x1b04 && a < 0x1bd4 ? a | uint32_t(page) << 16 : a; }
  uint32_t get(uint16_t a) {
    if (a == 0x2d9c) return answers ? 0x55 : 0;
    if (a == 0x1bfc) {                         // the report: what is asked of it
      uint32_t sel = r[0x1bd4];
      if (mode == 1) return 0;                 // a dead one
      if (mode == 2) return rnd();             // nonsense
      if ((sel & 0x1f0000) == 0x90000) return 0x00100010; // DC small
      if (sel == 0xf0) return 0x83e80000 | 50; // and the correlation, in the middle
      if ((sel & 0xff0000) == 0x060000) return sel & 1 ? 0x3000'3000 : 0x20;
      if ((sel & 0x1f0000) == 0x040000) return 0x01230045 + (sel >> 24);
      return 0x83e80000 | 1000;                // gain 1000, ready
    }
    return r[key(a)];
  }
  uint32_t read32(uint16_t a) override { op(); return get(a); }
  uint8_t read8(uint16_t a) override { op(); return get(a & ~3) >> (a & 3) * 8; }
  void write32(uint16_t a, uint32_t v) override { op(); if (a == 0x1b00) page = v & 0xf; r[key(a)] = v; }
  void write8(uint16_t a, uint8_t v) override { op(); int s = (a & 3) * 8; auto &x = r[key(a & ~3)]; x = (x & ~(0xffu << s)) | uint32_t(v) << s; }
  static int sh(uint32_t m) { return __builtin_ctz(m); }
  uint32_t rf_read(uint8_t p, uint16_t a, uint32_t m) override { op(); return (f[p][a] & m) >> sh(m); }
  void rf_write(uint8_t p, uint16_t a, uint32_t m, uint32_t v) override { op(); f[p][a] = (f[p][a] & ~m) | ((v << sh(m)) & m); }
  uint32_t coex_read(uint16_t a) override { op(); return coex[a]; }
  void coex_write(uint16_t a, uint32_t m, uint32_t v) override { op(); coex[a] = (coex[a] & ~m) | ((v << sh(m)) & m); }
  void wait_us(uint32_t) override { ++waits; }
};
static const uint16_t kept[] = {0x70, 0x520, 0x820, 0x824, 0x1c3c, 0x1d58, 0x1864, 0x4164, 0x180c, 0x410c, 0x186c, 0x416c, 0x1a14, 0x1e70, 0x80c, 0x1d70, 0x1e7c, 0x18a4, 0x41a4};
static const uint8_t keptrf[] = {0x0, 0x1a, 0x55, 0x63, 0x87, 0x8f, 0xde};
static void boot(Chip &c) {
  for (auto a : kept) c.r[a] = c.rnd();
  for (int p = 0; p < 2; p++) { for (auto a : keptrf) c.f[p][a] = c.rnd() & 0xfffff; c.f[p][0x18] = 0x13124 + 112; c.f[p][0x0] = 0x33e14; c.f[p][0x56] = 0x51; c.f[p][0x42] = 60; }
  c.coex[0x38] = 0x7700; c.r[0x520] &= 0xff00ffffu;                 // not paused
}
static bool back(Chip &c, Chip &w) {
  bool ok = c.coex[0x38] == w.coex[0x38];
  for (auto a : kept) if (c.r[a] != w.r[a]) { printf("  %x: %x, was %x\n", a, c.r[a], w.r[a]); ok = false; }
  for (int p = 0; p < 2; p++) for (auto a : keptrf) if (c.f[p][a] != w.f[p][a]) { printf("  rf %d %x: %x, was %x\n", p, a, c.f[p][a], w.f[p][a]); ok = false; }
  return ok;
}
int main() {
  { Chip c, w; boot(c); w = c; Dpk8822c d; auto r = d.run(c);
    printf("good chip: ok %d %d gs %x %x txagc %x %x slow %d, %d accesses, %d waits\n", r.ok[0], r.ok[1], r.gs[0], r.gs[1], r.txagc[0], r.txagc[1], r.slow, c.ops, c.waits);
    CHECK(r.ok[0] && r.ok[1] && !r.slow && back(c, w));
    CHECK(r.gs[0] == ((1000 * 910 >> 10) + 5) / 10);
    CHECK((c.r[0xc0000 | 0x1b08] >> 31) == 1 && (c.r[0xc0000 | 0x1b60] >> 31) == 1 && !(c.r[0xc0000 | 0x1b08] & 0xc000));
    CHECK((c.r[0xa70] & 0x3ff) == 0x3ff);
    // 20 coefficients of each path are in: I as read, Q turned round
    int full = 0; for (int i = 0; i < 20; i++) full += c.r[0xc0000 | (0x1b0c + i * 4)] != 0;
    CHECK(full == 20);
    int before = c.ops; for (int i = 0; i < 20; i++) d.track(c);
    CHECK(c.ops > before);
    for (int i = 0; i < 60; i++) { c.f[0][0x42] = c.f[1][0x42] = 80; d.track(c); }     // hotter: 10 steps, 9 by the kernel's mean, which rounds down
    CHECK((c.r[0x80000 | 0x1b58] & 0x7f) == (unsigned(-9) & 0x7f) && (c.r[0xa0000 | 0x1b58] & 0x7f) == (unsigned(-9) & 0x7f)); }
  { Chip c, w; boot(c); c.answers = false; w = c; Dpk8822c d; auto r = d.run(c); CHECK(!r.ok[0] && !r.ok[1] && r.slow > 0 && back(c, w)); }
  for (int mode : {1, 2}) for (unsigned s = 1; s < 200; s++) { Chip c, w; c.seed = s; boot(c); c.mode = mode; w = c; Dpk8822c d; auto r = d.run(c); CHECK(back(c, w)); CHECK(r.gs[0] && r.gs[1]); d.track(c); 
    if (bad) break; }
  int n; { Chip c; boot(c); Dpk8822c d; d.run(c); n = c.ops; }
  int thrown = 0; for (int at = 0; at < n && !bad; at++) { Chip c, w; boot(c); w = c; c.fail_at = at; Dpk8822c d; try { d.run(c); } catch (const std::runtime_error &) { ++thrown; }
    if (c.coex[0x38] != 0x7700) c.coex[0x38] = 0x7700;                                 // coex_run_5g puts it back
    CHECK(back(c, w)); int o = c.ops; d.track(c); CHECK(c.ops == o); }
  printf("%d accesses, each failing once: %d thrown\n", n, thrown); CHECK(thrown == n);
  puts(bad ? "FAILED" : "dpk: ok"); return bad != 0;
}
