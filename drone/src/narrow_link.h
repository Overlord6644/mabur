#pragma once
// Wyvern: the camera's half of the 10 and 5 MHz switch (the ground's: narrow_ctl.h
// in mabur-ground). The same power in half the width reaches 3 dB further, in a
// quarter 6, but a radio hears only the width it is at: both change together.
//
// Announced: the ground asks (the width of the rung in every RCF). The camera says
// so in a Telem, holds its video, changes, and sends again only once an RCF sent at
// the new width came in: nothing goes to a deaf receiver. If none comes, back.
//
// Lost: behind an obstacle there is no time to ask. When nothing passes any more
// both go to the narrowest channel, the one that reaches furthest, and wait for each
// other there. No going through the widths: two that search miss each other, and in
// the simulator that cost all that the narrow channel gained.
//
// Still nothing after kSearchMs: the session is gone too. The camera then goes from
// one channel to the other, slowly, the ground four times as fast, so that they meet
// whatever the phase, on the wide one or, too far for that, on the narrow one. After
// kRoamMs, and at every start, it is the wide channel alone.
#include <cstdint>

namespace mabur {

// 0 = the wide channel (20 or 40 MHz), 10 or 5.
inline uint8_t meeting_width(bool five) { return five ? 5 : 10; }

class NarrowLink {
 public:
  static constexpr uint64_t kTryMs = 120;      // no RCF at the new width for so long: back
  static constexpr uint64_t kLostMs = 400;     // no RCF at all: search
  static constexpr uint64_t kSearchMs = 1000;  // then the wide channel: the ground holds the session for 1 s
  static constexpr uint64_t kTurnMs = 2000;    // then so long at each (the ground: 500)
  static constexpr uint64_t kRoamMs = 120000;  // for so long at most
  static constexpr uint64_t kRetryMs = 1000;   // a failed order is not followed again for so long

  enum class Do : uint8_t {
    Nothing,
    Go,      // announce at(), hold the video, change to at(), then tuned()
    Resume,  // the ground is there too: let the video go
    Tune,    // change to at() without a word, let the video go, then tuned()
  };

  // An accepted RCF: the width it asks for, the one it was sent at, and the widths
  // the ground searches (none: an older ground, or switched off there).
  void rcf(uint8_t want, uint8_t sent, bool ten, bool five, uint64_t now) {
    if (sent != at_) return;  // from before a change
    ten_ = ten;
    five_ = five;
    heard_ = now;
    searching_ = roaming_ = false;
    if (trying_) {
      if (tuned_) { trying_ = false; due_ = Do::Resume; }
      return;
    }
    if (want == at_ || now < retry_at_ || due_ != Do::Nothing) return;
    from_ = at_;
    at_ = want;
    trying_ = true;
    tuned_ = false;
    due_ = Do::Go;
  }

  // The radio changed as told, at `now`.
  void tuned(uint64_t now) { tuned_ = true; since_ = now; if (trying_) heard_ = now; }

  Do next(uint64_t now) {
    if (due_ == Do::Nothing) {
      if (trying_) {
        if (tuned_ && now >= since_ + kTryMs) {
          at_ = from_;
          trying_ = false;
          retry_at_ = now + kRetryMs;
          heard_ = now;
          due_ = Do::Tune;
        }
      } else if (searching_) {
        if (now >= lost_ + kSearchMs) {
          searching_ = false;
          roaming_ = true;
          turn_ = now;
          at_ = 0;
          due_ = Do::Tune;
        }
      } else if (roaming_) {
        const bool over = now >= lost_ + kRoamMs;
        if (over || now >= turn_ + kTurnMs) {
          turn_ = now;
          if (over) roaming_ = ten_ = false;
          const uint8_t to = over || at_ ? 0 : meeting_width(five_);
          if (to != at_) { at_ = to; due_ = Do::Tune; }
        }
      } else if ((ten_ || at_) && now >= heard_ + kLostMs) {
        searching_ = true;
        lost_ = now;
        const uint8_t to = meeting_width(five_);
        if (to != at_) { at_ = to; due_ = Do::Tune; }
      }
    }
    const Do d = due_;
    due_ = Do::Nothing;
    return d;
  }

  uint8_t at() const { return at_; }

 private:
  uint8_t at_ = 0, from_ = 0;
  bool trying_ = false, tuned_ = false, searching_ = false, roaming_ = false, ten_ = false, five_ = false;
  Do due_ = Do::Nothing;
  uint64_t since_ = 0, heard_ = 0, lost_ = 0, turn_ = 0, retry_at_ = 0;
};

}  // namespace mabur
