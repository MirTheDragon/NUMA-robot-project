# Computing time per update

**Code:** 6355fe1, 34e5380 and d9b8907

**Question:** Is the new code still light enough for the Raspberry Pi 4?

**Setup:** Function times on the laptop, not on the Pi. Shares are more useful than absolute times.

## Result

- Walking: 2.5 to 2.5 µs per update. Turning: 22 to 2.4 µs. Standing: 53 to 2.1 µs, mostly debug printing that is now off.
- Writing the servos over I2C probably costs far more: about 18 ms at 100 kHz against an 8 ms loop. That is an estimate.

## Decision

No change needed for speed. Checking the I2C clock on the Pi is still open.

## Missing

- Never measured on the Pi.
- Only the figures below and in the CSV survived. The separate runs were not saved.
