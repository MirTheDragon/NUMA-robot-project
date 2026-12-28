# Smoothing on the body instead of the stick

- Question: Is a gentler braking limit on the body, looking ahead at the feet, better than the low-pass?
- Context: A = low-pass. B = own braking limit. C = also looks at the feet. D = follower with limits in cm/s2, speeding up/braking, + is look-ahead in s. Simulator with 5 kg body and 0.5 kg legs, servo speed falling with load, 1 ms physics, 8 ms robot tick. Knee percentages are of half the stall torque.
- Result: B and C were worse, knee peak up to 186%, because the feet change plan at once. D was as good as the low-pass.
- Decision: Mir said the follower is for the joystick only (02:15 UTC), so B and C were dropped.
- Missing: nothing.
- Runs in the CSV: 99.
