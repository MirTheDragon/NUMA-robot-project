# Middle feet further out on the present gears, and how close the servos are to their power limit

**Code:** the sprint 60 trial with its values set from outside (28-0540), then the 38 cm version built into the code on 42622f9. The 38 cm version was pushed after this round as 068ea7c. "In the repository" below means the sprint before it, f19dbcd.

**Question:** Mir chose the 84 cm/s sprint, asked how close it is to the mechanical power limit, then said the gear ratios can not be changed. That sprint needs side joints 1.9 times as fast. Mir then asked for the middle legs in a wider stance: how fast does it get on the present gears (side ratio 2.25)?

**Setup:** 3 legs, 24.2 cm high, front and back step circles further out than the middle ones. For each width of the middle feet all other values were searched, with start, steady running, stop and one change to the side in every try. Foot lift at least 2.5 cm.

## The 84 cm/s pose on the present gears

Unchanged it reaches 43 cm/s with 130 cm/s slip. Asked for less: 57 cm/s with slip 17, 52 cm/s with slip 4.3.

## Speed against the width of the middle feet

| Middle feet, cm | Speed, cm/s | Vertical hip, average / peak | Knee, average / peak | Slip steady / at the start, cm/s |
|---|---|---|---|---|
| 32 | 60 | 88% / 106% | 34% / 63% | 5 / 6 |
| 35 | 65 | 100% / 119% | 34% / 64% | 5 / 6 |
| 38 | 68 | 108% / 132% | 45% / 79% | 5 / 6 |
| 41 | 70 | 115% / 140% | 51% / 80% | 4 / 8 |
| 44 | 72 | 125% / 152% | 52% / 81% | 4 / 19 |
| 47 | 72 | 140% / 189% | 58% / 79% | 8 / 82 |

Corner feet end up 15 to 18 cm to the side and 24 to 26 cm ahead or behind.

In 38 sudden moves none passed the knee limit from 35 to 44 cm (highest knee 84, 97, 97 and 100%). With servos 20% weaker the vertical hip peaks at 150% (35 cm), 164% (38), 176% (41) and 201% (44, stall).

## Foot lift

With 2.5 to 2.7 cm the feet catch on 10 mm bumps at every width from 35 cm. At 38 cm, 3.0 cm lift is enough for 10 mm (slip 6 cm/s), for the loss of 0.3 cm/s. 12.5 mm still catches. At 41 cm they still catch with 3.2 cm.

## The 38 cm version in the code, against the sprint in the repository

| | In the repository | 38 cm |
|---|---|---|
| Speed ahead or back, cm/s | 50 | 67 |
| Vertical hip, average / peak | 106% / 126% | 107% / 132% |
| Knee, average / peak | 24% / 50% | 45% / 81% |
| Horizontal hip, peak | 64% | 114% |
| Slip, cm/s | 2.5 | 5 |
| To the side, cm/s | 38 | 36 |
| 152 sudden sprint moves: mean and highest knee, parts over the limit | 45%, 57%, 0 | 82%, 102%, 1 |
| 152 sudden moves of all kinds, B held: highest knee, parts over | 103%, 1 | 108%, 2 |
| Servos 20% weaker: vertical hip / knee peak | 157% / 59% | 163% / 99% |
| Servos 30% weaker | 180% / 68% | 187% / 109% |
| Servos 15% slower: speed / slip | 46 / 5.1 | 59 / 7.4 |

Set heights from 12 to 24 cm work. From the crouch (12.2 cm) the start slips 19 cm/s, and 25 when pressed again on the way down. The walk with 3, 2 and 1 legs is unchanged. No collisions.

## Mechanical power

Most power a servo can give on the straight speed-torque line: a quarter of stall torque times top speed. Horizontal hip and knee 6.8 W, vertical hip 11.9 W, all 18 together 153 W. Only power that drives the leg is counted.

| Average / peak of the busiest servo | Repository, 50 cm/s (18.2 cm high) | 38 cm, 67 cm/s | 84 cm/s, faster side joints |
|---|---|---|---|
| Horizontal hip | 5% / 31% | 14% / 70% | 18% / 97% |
| Vertical hip | 3% / 30% | 8% / 80% | 6% / 41% |
| Knee | 5% / 58% | 13% / 86% | 5% / 47% |
| Whole robot | 4% / 8% | 11% / 17% | 9% / 15% |

Averages are over all servos of a kind, peaks are the 99th percentile of the busiest one. In every swing the horizontal hips and knees reach their top speed with little torque. The sprint is limited by servo speed, not by power.

## Decision

Mir: gear ratios stay as they are. He then approved the 38 cm version, pushed as 068ea7c.

## Missing

The search tables hold the values asked for, not the start of each search. Nothing has run on the real robot.
