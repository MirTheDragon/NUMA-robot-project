# Fastest sprint pose, made symmetric front to back

**Code:** the pose trial of [28-0500](2026-12-28-0500-sprint-poses.md). Not in the repository.

**Question:** Mir asked to mirror the fastest pose back to front, make it more symmetric, and see if it keeps its speed. Read as the pose of 77 cm/s from 28-0500, whose counter shows about 80 at times.

**Setup:** 3 legs, 24.2 cm high, steady sprint. First only the foot places changed. Then three searches with equal front and rear corner feet and the middle feet at 0, with the limits of 28-0500 (slip about 5 cm/s, vertical hip 190%, knee 100%), and one that also scores the start and a sudden stop. The found poses then ran ahead, back, sideways, over bumps, with weaker servos and through 38 sudden moves with B held.

## Mirroring only

| Corner feet, side / ahead or behind, cm | Speed, cm/s | Vertical hip average / peak | Knee peak | Slip, cm/s |
|---|---|---|---|---|
| As found: front 28 / 20, rear 8 / 23 | 77.3 | 153% / 192% | 97% | 4.8 |
| Front and rear swapped, the same as running backward | 70.9 | 169% / 266% | 107% | 9.2 |
| Rear mirrored to the front: all 8 / 23 | 72.1 | 99% / 158% | 134% | 4.5 |
| Front mirrored to the rear: all 28 / 20 | 73.5 | 203% / 280% | 90% | 10.8 |
| Halfway: all 18 / 23 | 74.7 | 152% / 198% | 67% | 6.7 |

## Tuned again

| | As found | Symmetric, fastest | Symmetric, tuned with start and stop |
|---|---|---|---|
| Speed ahead / back, cm/s | 77 / 71 | 75 / 75 | 68 / 68 |
| Middle feet, cm | 46.5 | 46.4 | 40.1 |
| Corner feet, side / ahead or behind, cm | 28 / 20 and 8 / 23 | 15.6 / 23.4 | 16.1 / 23.2 |
| Beat, s | 0.27 | 0.30 | 0.30 |
| Vertical hip, average / peak | 153% / 192% | 139% / 170% | 117% / 143% |
| Knee, average / peak | 66% / 97% | 63% / 89% | 57% / 90% |
| Horizontal hip, peak | 141% | 134% | 112% |
| Landing hit, N·m | 9.8 | 4.2 | 4.4 |
| Slip steady / at the start / in a sudden stop, cm/s | 4.8 / 83 / 33 | 5.0 / 88 / 28 | 5.0 / 7.5 / 3.7 |
| Speed / slip, servos 15% slower | 70 / 11 | 61 / 98 | 62 / 10 |
| Vertical hip peak, servos 20% weaker (stall is 200%) | 281% | 301% | 181% |
| Knee peak, servos 20% weaker | 118% | 107% | 111% |
| 38 sudden moves: highest knee, parts over the limit | 136%, 13 | 110%, 12 | 107%, 5 |
| Same: highest slip, cm/s | 80 | 88 | 10 |
| Bumps of 5 mm: speed / slip, start included | 60 / 35 | 48 / 112 | 56 / 74 |

- The symmetric pose loses 2 to 3 cm/s ahead and gains 4 back. The three searches ended at 72 to 75 cm/s, so 75 is the best run and not a common one.
- Corner feet further to the side load the knee less and the vertical hip more. Between 14 and 18 cm both stay in the limits.
- All three catch their feet on 5 mm bumps. They lift the feet 1.8 to 2.5 cm. Why they catch was not looked into.
- No collisions, smallest gap 4.7 cm.

## Decision

None. Exploration only.

## Missing

- Nothing was measured on the real robot. The simulator does not let an overloaded servo give way.
- A higher foot lift was not tried for these poses.
