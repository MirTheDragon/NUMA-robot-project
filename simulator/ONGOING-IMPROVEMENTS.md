# Ongoing improvements to the walking code

State of 28 December 2026. All figures come from the simulator, at a body height of 18.2 cm, not from
the robot.

## What this branch has now

- Feet lift, swing and land gently, and the body speeds up and brakes gradually.
- Limited jerk: 20 m/s³ for the body (`bodyJerk`) and 360 m/s³ for a swinging foot (`footJerk`).
- The walk follows the sticks smoothly and stops exactly on them (`followSticks`). A full stick move takes
  0.1 s when speeding up, and 0.2 s when slowing down or changing direction.
- No more slowdown when the legs change over: a foot swings only once it is 1 cm up (`clearHeight`).
- The groups lift at even distances and in a fixed order, also with 1 leg at a time.
- Top speeds of 25, 12.5 and 5 cm/s with 3 legs, 2 legs and 1 leg at a time: 1, 1/2 and 1/5.
- Turning and curves step ahead along the curve, with full steps.
- Step circles with a radius of 10 cm for every walk cycle (`stepAreaRadius_` in `PathPlanner.hpp`).
- A stance of 36 cm in the crouch, narrowing to 32 cm when standing up. The body tilts around a point
  10 cm above its centre.
- A + double-tap Up stands up to 18.2 cm, A + double-tap Down goes back to the crouch.

Against the original code on the same test route:

| | 3 legs at a time | 2 legs | 1 leg |
|---|---|---|---|
| Highest knee load, % of its limit | 107 to 97 | 120 to 59 | 110 to 77 |
| Highest knee load at sudden stick moves, % | 125 to 128 | 138 to 81 | 137 to 67 |
| Sudden stick moves over the knee limit, of 144 | 20 to 5 | 14 to 0 | 24 to 0 |
| Highest horizontal hip load, % | 71 to 34 | 80 to 26 | 61 to 30 |
| Highest vertical hip load, % | 140 to 111 | 153 to 125 | 179 to 154 |
| Distance, cm | 509 to 681 | 533 to 338 | 517 to 126 |
| Average power, W | 34 to 33 | 25 to 27 | 24 to 24 |

The limit is half of what the servo can hold at standstill. The hip loads leave out the highest 0.1% of
the time. With 2 legs and 1 leg the new code is slower.

## Still open

1. **Knee peaks with 3 legs.** Sudden stick moves can still push a knee over its limit. The knee has to
   work hardest when a foot that carries weight stands far under the body. Shorter steps help: with 8 cm
   circles the highest knee load on the test route is 67%, for 3% less distance and more steps.
2. **Start with 1 leg at a time** (`isTimeToLift`). About 2.5 s after the start the body slows down once,
   for about a second.
3. **Collisions.** Every run checks bones (25 mm), knees (50 mm) and feet (35 mm) for contact. None has
   been found with 8, 10 or 12 cm circles. From 16 cm circles on, legs touch each other in turns.
4. **Simulator on Windows.** It now runs on Linux too. That change has not been tried on Windows yet.

`sim/sudden.txt` to `sim/sudden4.txt` are test walks with 36 sudden stick moves each. They show knee peaks
that the normal test route misses.
