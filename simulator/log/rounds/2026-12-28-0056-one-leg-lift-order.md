# Lift order of the 1-leg walk

**Code:** 6355fe1, 046ceeb and trials

**Question:** Which order and overlap make the 1-leg walk even and stable?

**Setup:** `long`, forward, 18.2 cm. Legs are numbered 0 to 5: right, front right, front left, left, back left, back right.

## Result

- Speed variation: original 62%, 12 cm version 12%, "apart" with overlapping lifts 7%.
- Overlap plus a quicker swing reaches 7.3 cm/s, but goes past the servo speed.

## Decision

A fixed order with even pauses became part of b75ac75. Overlap was dropped later: see `2026-12-28-0142-tried-and-dropped.md`.

## Missing

- Joint loads and collisions of the variants were not checked.
- Two combinations were not measured: "apart" with a quick swing, and "wave" with overlap and a quick swing.
