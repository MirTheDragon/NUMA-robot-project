# Round 2: level body, steps limited by reach

**Code:** 6355fe1, 7522b07 and 34e5380 (round 2)

**Question:** Does keeping the body level while walking, and not stepping further than a leg reaches, spare the knees?

**Setup:** The 16 standard tests (`benchmark` and `route`), chosen by Mir: forward, left and one diagonal, 10 s each, 5 mm bumps, fine time steps. Walks of 6 to 10 s came within 1 to 5% of 20 s walks, so 10 s is enough. The larger check uses 108 conditions per version (second CSV).

## Result

- Averages over the 16 tests, original / round 1 / round 2: knee 88 / 94 / 59%, knee jolt 160 / 90 / 56 N·m/s, power 33 / 32 / 26 W, distance 509 / 466 / 416 cm.
- Walks over the limit in the larger check, of 432: 217 / 127 / 34.
- A second run at 21:16 UTC gave exactly the same figures.

## Decision

Round 2 replaced round 1. Bumps add noise, so Mir decides on general trends and not on single peaks.

## Missing

- The CSVs have the vertical hip at 60 kg·cm.
- The shorter-walk comparison (6, 8, 10 against 20 s) survived only as "within 1 to 5%".
