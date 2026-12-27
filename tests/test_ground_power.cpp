// Wyvern: less transmit power on the ground (drone/src/ground_power.h).
#include "ground_power.h"
#include "mtest.h"
using mabur::GroundPower;

TEST(cut_only_disarmed_and_fast_for_a_while) {
  GroundPower g;
  CHECK(!g.step(true, 4, 1000));
  CHECK(!g.step(true, 4, 3999));
  CHECK(g.step(true, 4, 4000));
  CHECK(g.step(true, 2, 5000));
}

TEST(full_at_once_on_arming_and_on_a_slow_link) {
  GroundPower g;
  g.step(true, 4, 0);
  CHECK(g.step(true, 4, 5000));
  CHECK(!g.step(false, 4, 5100));
  CHECK(!g.step(true, 4, 5200));  // disarmed again: from the start
  CHECK(g.step(true, 4, 8200));
  CHECK(!g.step(true, 1, 8300));
}

TEST(never_under_the_chips_own_table_nor_more_than_in_flight) {
  const auto p = GroundPower::less({12, 12, 12, 10, 8, 2, 0, -3}, 10);
  CHECK(p[0] == 2 && p[3] == 0 && p[5] == 0 && p[6] == 0 && p[7] == -3);
  CHECK(GroundPower::less({12, 12, 12, 10, 8, 2, 0, 0}, 0)[0] == 12);
}

MTEST_MAIN
