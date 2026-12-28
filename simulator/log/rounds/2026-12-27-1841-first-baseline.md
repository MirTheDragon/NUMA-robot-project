# First baseline of the original code

**Code:** 6355fe1 (original)

**Question:** How does the original code walk before anything is changed?

**Setup:** Walk straight ahead for 10 s at 12.2 cm height, all three walk cycles. **Placeholder model:** 3 kg robot and servos of 25 kg·cm and 0.16 s/60°. No gear ratios, no suspension.

## Result

- Distance with 3 / 2 / 1 legs at a time: 194 / 212 / 32 cm. Energy: 61 / 50 / 554 J per metre.
- The fewer legs lift at a time, the harder the knee is loaded and jolted.
- Bugs found on the way: a typo in the X button ("clikc"), strobe that never switched on, buttons that stuck, and a head range that did not match the robot.

## Decision

Fix the bugs (d7977a9) and try softer steps.

## Missing

- Loads are not comparable with rounds after 20:06 UTC, because the servo and weight figures were placeholders.
- Only the figures below and in the CSV survived. The separate runs were not saved.
