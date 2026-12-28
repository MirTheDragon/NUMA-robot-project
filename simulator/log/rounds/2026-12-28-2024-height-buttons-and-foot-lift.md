# Height buttons, higher steps, and the slip at 15.2 cm

**Code:** 1b8313f as "before the freeze fix", 2d32a90 as "freeze fix", 020eb82 as "new". The sprint is the 40 cm/s one of 8d7e1f0.

**Question:** After runs on the robot Mir asked for: a double tap that works, no going down while tapping up, "the max center up should be the same as original code", more height per tap, and "another cm of lift" because "suspension and joint slag makes it drag a bit too much in the handover". The sprint round found that the freeze fix made the 3-leg walk slip at 15.2 cm.

**Setup:** Full stick ahead for 8 s, sudden.txt and sprint.txt, 1 ms steps. Random driving as in [28-1957](2026-12-28-1957-frozen-and-stray-legs.md). Button presses sent to the whole program. Slip and loads leave out the highest 1% of the time.

## Result: slip at 15.2 cm, 3 legs

| Version | Speed cm/s | Slip cm/s |
|---|---|---|
| Before the freeze fix | 24.9 | 3.7 |
| Freeze fix | 23.1 | 30.7 |
| Without the limit on the lift | 24.9 | 2.2 |
| Limit, but at least 1 cm (chosen) | 24.8 | 2.7 |
| At least 2 cm / 3 cm | 24.8 / 24.8 | 2.4 / 2.4 |

The freeze fix let a foot lift as little as 0.5 cm where the leg folds no further, and it then dragged. Lifted feet more than 1 cm astray while walking and changing height: 1.2% with the freeze fix, 1.3% with at least 1 cm, 2.6% with 2 cm, 9.0% without the limit, 18.2% before the freeze fix.

## Result: foot lift 5 cm instead of 4, 3 legs, straight ahead

| Height | Slip, 4 cm | Slip, 5 cm | Knee, 4 / 5 cm | Speed, 4 / 5 cm |
|---|---|---|---|---|
| 12.2 cm | 0.3 | 0.2 | 46 / 45% | 24.9 / 24.7 |
| 17.2 cm | 0.2 | 0.2 | 62 / 63% | 25.0 / 24.9 |
| 22.2 cm | 0.5 | 0.9 | 76 / 77% | 25.0 / 24.9 |
| 25.0 cm | 1.3 | 5.8 | 77 / 79% | 24.9 / 24.7 |
| 27.2 cm | 6.4 | 13.8 | 77 / 77% | 24.7 / 24.4 |
| 30.0 cm | 18.7 | 26.6 | 68 / 66% | 24.3 / 24.1 |

The simulator has no slack in the joints, so it does not show the dragging that Mir saw or the gain. Feet astray with 5 cm: 2.7% more than 1 cm, 0.04% more than 3 cm (changing height).

At 25 cm on sudden.txt with 3 legs: highest knee 112%, 2 parts over the limit, slip 4.7 cm/s. Sprint route at 25 cm: highest knee 83%, slip 6.2 cm/s. No collisions.

## Result: standing up high

The legs are stretched at 38.7 cm with the feet at 32 cm. With 45 cm asked, feet missed their place by up to 9 cm in 95% of the time while walking. Now the body stops at 38.5 cm, and comes down to 30 cm before the first step: 0.0% more than 1 cm astray.

## Result: buttons

Old: two taps within 0.4 s always went to 18.2 cm, also from above, so tapping up quickly went 24.2, 18.2, 21.2, 18.2. From the crouch a double tap ended where two single taps end, so it seemed to do nothing. New: 15 series of taps up and down, 0.2 to 0.7 s apart, all ended where they should. Not tested with a real gamepad.

## Decision

Mir: "the up and down taps should move it further" (5 cm is Claude's proposal), "make it an event double tap for 25cm", "no need to simulate that. just push it to robot for testing". Pushed as 020eb82. Walking no higher than 30 cm and at least 1 cm lift: Claude.

## Missing

- 45 cm cannot be reached with these legs. 40 cm is the most, with the feet at 28 cm.
- Whether 5 cm lift stops the dragging on the robot.
