# Full evaluation of the new settings (round 3)

**Code:** 6355fe1 against d9b8907 (new settings, 8 cm step circles), with the steps between them

**Question:** What do all changes together gain, and what does each one add?

**Setup:** 120 walks, turns and looks over small bumps at 18.2 cm. Vertical hip at 60 kg·cm. The first CSV holds the saved scores of the route, `-tables` holds the tables of the report.

## Result

- Route, 3 / 2 / 1 legs: knee load 82 to 46, 80 to 35 and 116 to 40%. Knee jolt 97 to 34, 144 to 28 and 179 to 23 N·m/s. Vertical hip 119 to 102, 157 to 106 and 176 to 127%.
- Distance 553 to 657, 686 to 381 and 580 to 163 cm: 2 legs and 1 leg get much slower.
- In a straight walk the vertical hips do not improve (152 to 183%).
- Limiting the body to 200 cm/s² cuts the worst 3-leg knee jolt from 154 to 41 N·m/s. A stronger limit or a stick filter on top adds almost nothing.

## Decision

Keep 200 cm/s² and no stick filter for now. Mir approved the code on 28 December at 00:33 UTC (d9b8907).

## Missing

- The stick filter conclusion was replaced on 28 December, after the jerk limit came in: see `2026-12-28-0227-joystick-follower.md`.
- Model without suspension and landing hits, so knee loads are lower than in later rounds.
