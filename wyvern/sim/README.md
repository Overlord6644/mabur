# Replay of real flights, offline

`sim.cpp` runs the real `LadderController`, `S1LossWindow`, `RcAgent`, `AirClock` and `ChipPace` with the real settings
files over the signal of real flights (`traces.py` makes the traces from pcpilot's flight logs; they are not in git).
The air, the encoder's picture sizes, the FEC and the resends asked by the ground are simple models.
`b.sh` builds, `fin.sh` compares before and after, `bad-flight.sh` replays the flight with 1 s of delay, `models.sh`
has the four versions of the air. The paths in them are of our PC.

Tuned on Dec 26, 21-22h. Not tuned on Dec 27: without repeats it gives 2.3 Mbit/s at 24 % signal (real 2.3).
With the radio's own repeats it needs the chip's own queue (`-chip 145`, its real size): 938 ms at worst, 917 were
measured; with a short queue (`-chip 8`) only 224.

Weak points: freezes under 18 % signal (few real seconds to compare with), and how fast the chip's queue can be read.
`enc_pk100` in the camera's log counts at 90 pictures a second: at 30 it reads three times too high.

`rival.cpp` puts two other links in the same air: APFPV with aalink (Realtek repeats, up to 32) and WFB-ng with
adaptive-link's default profiles (`-wfb`). Checked against APFPV's real flights only: its bitrate comes out 20 to 30 % low.
WFB-ng is a model of its code and default files, never flown by us. `-tick 100` in `sim.cpp` is the camera's old wait for a keyframe.
