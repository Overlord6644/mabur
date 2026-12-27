# Replay of real flights, offline

`sim.cpp` runs the real `LadderController`, `S1LossWindow`, `RcAgent` and `AirClock` with the real settings
files over the signal of real flights (`traces.py` makes the traces from pcpilot's flight logs; they are not in git).
The air, the encoder's picture sizes, the FEC and the resends asked by the ground are simple models.
`b.sh` builds, `fin.sh` compares before and after, `models.sh` has the four versions of the air. The paths in them are of our PC.

Trust it for: bitrate, speed and queue without the radio's own repeats. Tuned on Dec 26, 21-22h; it then gave
2.3 Mbit/s at 24 % signal for the Dec 27 flight without repeats (real 2.3).
Do not trust it for: the radio's own repeats (`-ret`). With the camera's real 25 ms rule (`-ackw 25`) it gives
118 ms where 680 ms were flown. Nor for freezes under 18 % signal: few real seconds to compare with.
