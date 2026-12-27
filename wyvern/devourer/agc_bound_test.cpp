// The 8822E's AGC lower bound, read off devourer's own table by its own walker.
#include <cstdio>
#include "AgcLowerBound.h"
#include "PhyTableLoaderJaguar3.h"
extern "C" {
#include "Hal8822e_PhyTables.h"
}
static int bad;
static void board(uint8_t rfe, int low, int mid, int high) {
  jaguar3::AgcLowerBound b;
  jaguar3::PhyTableLoaderJaguar3::Load(array_mp_8822e_agc_tab, array_mp_8822e_agc_tab_len,
                                       jaguar3::Jaguar3PhyContext{0, rfe},
                                       [&](uint32_t a, uint32_t d) { b.row(a, d); });
  const int got[3] = {b.of(1), b.of(2), b.of(3)}, want[3] = {low, mid, high};
  for (int i = 0; i < 3; i++)
    if (got[i] != want[i]) { printf("FAIL rfe %d table %d: %d, want %d\n", rfe, i + 1, got[i], want[i]); bad++; }
}
int main() {
  jaguar3::AgcLowerBound none;
  if (none.of(2) != 13 || none.of(200) != 13) { puts("FAIL fallback"); bad++; }
  board(21, 2, 2, 3); // the Sphere Link's modem
  board(22, 2, 2, 3);
  board(23, 9, 9, 9);
  board(0, 9, 8, 9);
  puts(bad ? "agc bound: FAILED" : "agc bound: ok");
  return bad != 0;
}
