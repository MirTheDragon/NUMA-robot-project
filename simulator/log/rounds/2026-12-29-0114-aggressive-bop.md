# More aggressive bop to the beat

**Code:** 5498d53. The walk is unchanged.

**Question:** Mir about the bop: "might wanna make it more agressive". Can it hit much harder within the servo limits?

**Setup:** Real program with scripted buttons, 1 ms steps, at 12.2, 18.2, 24.2, 28 and 33 cm. Loads in % of the limit, which is half the stall torque, without the highest 1% of the time. Servo speed in % of the datasheet speed.

## Result, standing at 28 cm

| Bop | Drop | Beats per second | Fastest servo | Vertical hip | Knee |
|---|---|---|---|---|---|
| Before | 2.2 cm | 1.8 | 31% | 49% | 12% |
| Now | 4.5 cm, front 7° down | 2 | 85% | 61% | 23% |

- No collisions, smallest gap 3.0 cm at 18.2 and 28 cm. Balance stays above 24 cm.
- Full look up at 28 cm asks 152% of the knee's datasheet speed for a moment, so the feet slip there.
- Before the last change, with servos at 60% speed, the feet slipped 12 to 15 cm/s, vertical hip 71 to 74%.

## Tried and changed

- Dropping 4.5 cm from the robot's own height: the belly touched the floor at 18.2 cm. It now starts 1.5 cm higher and goes 3 cm lower.
- With the full look in the body the knees were asked for 208% of their speed. The body now joins in with a quarter of the look, as in the headbang.

## Decision

Mir saw the old and the new one next to each other and chose the new one. Pushed as 5498d53.

## Missing

Nothing ran on the real robot.
