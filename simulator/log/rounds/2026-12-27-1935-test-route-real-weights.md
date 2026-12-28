# Test route with the real weights

**Code:** 6355fe1 against 01b32c4

**Question:** Same comparison on a route with turns and stops, with the real weights.

**Setup:** New test `route`, 12.2 cm height. Body 5 kg and legs 0.5 kg each, given by Mir. The servo figures are still placeholders (25 kg·cm).

## Result

- Knee jolt, 3 / 2 / 1 legs: 79 to 56, 113 to 58, 153 to 52 N·m/s.
- Distance: 418 to 392, 460 to 351, 367 to 184 cm.
- Soft steps made the 2-leg walk carry more: knee 2.79 to 3.47 N·m, vertical hip 5.06 to 6.30 N·m.

## Decision

Turns became the next target, because both versions take short steps there.

## Missing

- Shares of stall torque use the placeholder servo. Joint torques in N·m are usable.
