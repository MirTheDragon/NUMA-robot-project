# Step circle size, 8 to 18 cm

**Code:** trials on d9b8907

**Question:** How large can the step circles be before feet slip or legs touch?

**Setup:** Radius 8 to 18 cm, stance 32, 34 and 36 cm, `benchmark` and `turning`, all cycles, 18.2 cm.

## Result

- Distance at 8 / 10 / 12 cm: 660 / 703 / 704 cm with 3 legs, 368 / 413 / 446 with 2, 144 / 160 / 169 with 1.
- Hardest landing: 1.5 / 2.2 / 2.4, 1.4 / 1.8 / 2.2 and 1.5 / 1.9 / 2.3 N·m.
- Feet slip from 14 cm, legs touch once at 16 cm and collide at 18 cm.

## Decision

Mir: "Stay at 12 then as the default" (046ceeb). **Replaced later:** 10 cm since 28 December, 02:52 UTC, see `2026-12-28-0247-step-circles.md`.

## Missing

- Servos in this round did not slow down under load yet.
- This sweep has no sudden stick moves, which is why the higher knee load at 12 cm only showed later.
