# Dip in body speed when the legs change over

**Code:** 6355fe1, 046ceeb and a trial

**Question:** How much does the body slow down at every change of legs?

**Setup:** `long`, 18.2 cm. "Asked by the code" is the planned speed, "simulated body" is what the body does. For turns on the spot the asked value is the speed of the feet.

## Result

- Dip going forward, original: 78 / 87 / 98% with 3 / 2 / 1 legs. 12 cm version: 9 / 5 / 46%.
- With 1 leg the asked speed itself drops when two legs run out of room shortly after each other.

## Decision

Smooth the changeover next, together with the jerk limit.

## Missing

- The trial was not run with 3 legs.
