#include "chip_pace.h"
#include "mtest.h"
using namespace mabur;

TEST(allowed_pages_follow_the_speed) {
  CHECK(ChipPace::allowed(6.0, 20) == 117 - 64);
  CHECK(ChipPace::allowed(1.0, 20) == 0);
}

TEST(asks_the_chip_only_when_it_could_be_too_much) {
  ChipPace p;
  int reads = 0, used = 0;
  auto rd = [&](int& u) { ++reads; u = used; return true; };
  p.handed(1400);                      // 12 pages
  CHECK(p.room(53, 1000, rd) && reads == 0);
  for (int i = 0; i < 4; ++i) p.handed(1400);
  CHECK(p.room(53, 2000, rd) && reads == 1);   // 60 handed, the chip has sent them
  for (int i = 0; i < 5; ++i) p.handed(1400);
  used = 60;
  CHECK(!p.room(53, 3000, rd));
  used = 50;
  CHECK(p.room(53, 5000, rd));
  CHECK(p.held() == 1);
}

TEST(a_chip_that_frees_nothing_is_not_waited_for) {
  ChipPace p;
  for (int i = 0; i < 10; ++i) p.handed(1400);
  auto rd = [](int& u) { u = 100; return true; };
  CHECK(!p.room(53, 1000, rd));
  CHECK(!p.room(53, 90000, rd));
  CHECK(p.room(53, 101000, rd) && p.stuck() == 1);
  for (int i = 0; i < 10; ++i) p.handed(1400);
  CHECK(p.room(53, 1000000, rd));      // left alone for a second
  CHECK(!p.room(53, 1102000, rd));     // then judged anew
}

TEST(a_slow_chip_still_freeing_pages_is_waited_for) {
  ChipPace p;
  for (int i = 0; i < 20; ++i) p.handed(1400);
  int used = 200;
  auto rd = [&](int& u) { u = used; return true; };
  for (uint64_t t = 1000; used > 60; t += 50000, used -= 10) CHECK(!p.room(53, t, rd));
  CHECK(p.stuck() == 0);
}

TEST(no_reading_means_no_holding_for_a_second_only) {
  ChipPace p;
  auto bad = [](int&) { return false; };
  auto full = [](int& u) { u = 100; return true; };
  for (int k = 0; k < 3; ++k) {
    CHECK(p.blind() == 0);
    for (int i = 0; i < 10; ++i) p.handed(1400);
    CHECK(p.room(53, 1000, bad));
  }
  CHECK(p.blind() == 1);
  for (int i = 0; i < 10; ++i) p.handed(1400);
  CHECK(p.room(53, 1000 + ChipPace::kLetUs - 1, full));
  CHECK(!p.room(53, 1000 + ChipPace::kLetUs, full));  // and paces again
}

MTEST_MAIN
