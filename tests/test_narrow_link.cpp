// Wyvern: the camera's half of the 10 and 5 MHz switch (drone/src/narrow_link.h).
#include "mtest.h"
#include "narrow_link.h"
using mabur::NarrowLink;
using Do = NarrowLink::Do;

// At 10 MHz since t, the ground there too.
static NarrowLink at_ten(uint64_t t, bool five = true) {
  NarrowLink n;
  n.rcf(10, 0, true, five, t);
  (void)n.next(t);
  n.tuned(t);
  n.rcf(10, 10, true, five, t);
  (void)n.next(t);
  return n;
}

TEST(follows_the_order_and_waits_for_the_ground) {
  NarrowLink n;
  n.rcf(0, 0, true, true, 1000);
  CHECK(n.next(1000) == Do::Nothing);
  n.rcf(10, 0, true, true, 1050);
  CHECK(n.at() == 10);
  CHECK(n.next(1050) == Do::Go);
  n.tuned(1080);
  n.rcf(10, 0, true, true, 1081);  // still in the queue from before
  CHECK(n.next(1081) == Do::Nothing);
  n.rcf(10, 10, true, true, 1100);
  CHECK(n.next(1100) == Do::Resume);
  CHECK(n.next(1101) == Do::Nothing);
  n.rcf(5, 10, true, true, 1200);
  CHECK(n.next(1200) == Do::Go);
  CHECK(n.at() == 5);
}

TEST(goes_back_when_the_ground_did_not_come) {
  NarrowLink n;
  n.rcf(10, 0, true, true, 1000);
  CHECK(n.next(1000) == Do::Go);
  n.tuned(1030);
  CHECK(n.next(1030 + NarrowLink::kTryMs - 1) == Do::Nothing);
  CHECK(n.next(1030 + NarrowLink::kTryMs) == Do::Tune);
  CHECK(n.at() == 0);
  n.tuned(1155);
  n.rcf(10, 0, true, true, 1200);  // the order still stands: not at once again
  CHECK(n.next(1200) == Do::Nothing);
  n.rcf(10, 0, true, true, 1500);
  n.rcf(10, 0, true, true, 1900);
  n.rcf(10, 0, true, true, 1030 + NarrowLink::kTryMs + NarrowLink::kRetryMs);
  CHECK(n.next(2200) == Do::Go);
}

TEST(from_five_it_goes_back_to_ten_if_the_ground_stayed) {
  NarrowLink n = at_ten(1000);
  n.rcf(5, 10, true, true, 1100);
  CHECK(n.next(1100) == Do::Go);
  n.tuned(1110);
  CHECK(n.next(1110 + NarrowLink::kTryMs) == Do::Tune);
  CHECK(n.at() == 10);
}

TEST(lost_it_waits_at_five_then_at_the_wide_channel) {
  NarrowLink n;
  n.rcf(0, 0, true, true, 1000);
  CHECK(n.next(1000 + NarrowLink::kLostMs - 1) == Do::Nothing);
  uint64_t t = 1000 + NarrowLink::kLostMs;
  CHECK(n.next(t) == Do::Tune);
  CHECK(n.at() == 5);
  n.tuned(t);
  CHECK(n.next(t + NarrowLink::kSearchMs - 1) == Do::Nothing);
  t += NarrowLink::kSearchMs;
  CHECK(n.next(t) == Do::Tune);
  CHECK(n.at() == 0);
  n.tuned(t);
  // no session either: from one to the other, slowly, then the wide channel for good
  CHECK(n.next(t + NarrowLink::kTurnMs - 1) == Do::Nothing);
  uint8_t was = 0;
  int turns = 0;
  for (const uint64_t end = t + 2 * NarrowLink::kRoamMs; t < end; t += 10)
    if (n.next(t) == Do::Tune) { CHECK(n.at() != was); was = n.at(); ++turns; n.tuned(t); }
  CHECK(turns > 50 && turns < 62);
  CHECK(n.at() == 0);
}

TEST(a_ground_heard_while_it_looks_for_it_ends_that) {
  NarrowLink n;
  n.rcf(0, 0, true, true, 1000);
  uint64_t t = 1400;
  while (t < 9000 && !(t > 4000 && n.at() == 5)) { if (n.next(t) == Do::Tune) n.tuned(t); t += 10; }
  CHECK(n.at() == 5);
  for (int i = 0; i < 100; ++i, t += 50) { n.rcf(5, 5, true, true, t); CHECK(n.next(t) == Do::Nothing); }
  CHECK(n.at() == 5);
}

TEST(found_again_it_stays_where_it_was_found) {
  NarrowLink n;
  n.rcf(0, 0, true, true, 1000);
  CHECK(n.next(1400) == Do::Tune);
  n.tuned(1405);
  n.rcf(5, 5, true, true, 1500);
  CHECK(n.next(1500) == Do::Nothing);
  CHECK(n.next(1500 + NarrowLink::kLostMs - 1) == Do::Nothing);
  CHECK(n.at() == 5);
  // lost again while already there: no tuning, the wide channel in the end
  CHECK(n.next(1500 + NarrowLink::kLostMs) == Do::Nothing);
  CHECK(n.at() == 5);
  CHECK(n.next(1500 + NarrowLink::kLostMs + NarrowLink::kSearchMs) == Do::Tune);
  CHECK(n.at() == 0);
}

TEST(a_ground_that_cannot_search_leaves_it_alone) {
  NarrowLink n;
  n.rcf(0, 0, false, false, 1000);
  CHECK(n.next(60000) == Do::Nothing);
  NarrowLink m;  // never heard anyone
  CHECK(m.next(60000) == Do::Nothing);
}

TEST(five_is_left_out_when_the_ground_does_not_use_it) {
  NarrowLink n;
  n.rcf(0, 0, true, false, 1000);
  CHECK(n.next(1400) == Do::Tune);
  CHECK(n.at() == 10);
}

MTEST_MAIN
