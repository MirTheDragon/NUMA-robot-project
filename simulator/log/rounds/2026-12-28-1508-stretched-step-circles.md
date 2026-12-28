# Front and back step circles further out

**Code:** the trial of [28-1355](2026-12-28-1355-side-gearing.md) with side joints 1.9 times as fast. Not in the repository.

**Question:** Mir asked to move the step circles of the front legs forward and of the back legs back, so that those legs are less bent and have more room to the middle legs. Does the 83 cm/s sprint get faster, or stay similar?

**Setup:** 3 legs, 24.2 cm high, middle feet at 32 cm, same limits and search as in 28-1355. The distance of the corner feet ahead or behind was fixed for each search, their distance to the side was free. Two more searches with a faster knee joint and one with a taller body.

## Moved without other changes

Corner feet 17.3 cm to the side.

| Ahead or behind, cm | Speed, cm/s | Slip, cm/s |
|---|---|---|
| 18.5 (before) | 82.8 | 1.9 |
| 21 | 81.8 | 4.9 |
| 23 | 79.9 | 11 |
| 25 | 76.2 | 20 |
| 27 | 67.0 | 30 |
| 29 | 60.8 | 38 |

## Tuned again at each distance

| Ahead or behind, cm | To the side, cm | Speed, cm/s | Knee peak | Vertical hip peak |
|---|---|---|---|---|
| 18.5 (before) | 17.3 | 83 | 81% | 107% |
| 21 | 18.7 | 84 | 65% | 112% |
| 23 | 20.7 | 76 | 53% | 122% |
| 26 | 18.7 | 64 | 61% | 110% |
| 23, body 27.2 cm high | 18.5 | 77 | 72% | 111% |
| 23, knee joints 1.25 times as fast | 19.6 | 82 | 72% | 118% |
| 26, knee joints 1.4 times as fast | 19.1 | 79 | 76% | 114% |

Further out the knee has to pull the foot in and push it out over the step, and its servo runs out of speed. Faster knees win most of it back, but the knee then carries more.

## The best poses in the checks

| | Before | 21 cm | 23 cm |
|---|---|---|---|
| Angle in the knee of the corner legs, average (smaller is more bent) | 61° | 67° | 72° |
| Middle leg, for comparison | 73° | 73° | 73° |
| Middle to corner step centre, cm | 23.6 | 24.9 | 25.6 |
| Closest the feet of a middle and a corner leg come, cm | 15.2 | 14.2 | 14.1 |
| Smallest gap between legs, cm | 6.5 | 6.5 | 6.6 |
| Step length, cm | 14.9 | 16.3 | 14.8 |
| Knee, average / peak | 62% / 81% | 50% / 65% | 33% / 53% |
| Vertical hip, average / peak | 85% / 107% | 92% / 112% | 97% / 122% |
| Horizontal hip, average / peak | 72% / 154% | 70% / 144% | 71% / 157% |
| Slip steady, cm/s | 1.8 | 4.1 | 4.9 |
| Servos 20% weaker: speed, horizontal hip peak (stall is 200%) | 78, 346% | 83, 197% | 76, 200% |
| 38 sudden moves: highest knee, parts over the limit | 111%, 1 | 102%, 1 | 77%, 0 |
| Same: highest slip, cm/s | 6 | 8 | 9 |
| Bumps of 5 mm: speed / slip | 77 / 2.4 | 78 / 4.1 | 71 / 4.9 |
| Bumps of 10 mm | feet catch | feet catch | feet catch |

No collisions.

## Decision

None. Exploration only.

## Missing

- Nothing was measured on the real robot. The simulator does not let an overloaded servo give way.
- One search per distance, so the speeds can be off by a few cm/s. 83 and 84 are the same.
- The stretched shape was not tuned for side joints 1.4 times as fast, or for today's gears.
- The servos react as quickly as with today's gears.
