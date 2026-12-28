# Peak acceleration of the body in the normal walk

- Question: Does a lower or higher peak acceleration of the body lower the knee load, and should braking have its own value?
- Context: 12b816c with 10 cm circles, body jerk 20 m/s3 and joystick follower 0.1/0.2 s. 432 sudden stick moves per setting with 3 legs (sudden to sudden12), 144 each with 2 legs and 1 leg, normal walk, bumps and stick test. The turning limit has the same number in deg/s2 x 100. sudden5 to sudden12 are extra walks made from fixed random seeds, not in the repository. Simulator with 5 kg body and 0.5 kg legs, servo speed falling with load, 1 ms physics, 8 ms robot tick. Knee percentages are of half the stall torque.
- Result: From 0.9 to 4 m/s2 the average of the 10 worst 3-leg knee moves stays at 90 to 92%, with 18 to 24 of 432 moves over the limit. 0.6 m/s2 is worse (95%, 23 moves) and takes 0.42 s to get up to speed instead of 0.20 s. Separate braking values make no clear difference. The jerk limit and the joystick follower already keep the acceleration at about 1.6 m/s2, so 2 m/s2 hardly ever limits it. 319 runs without a collision.
- Earlier: round 2026-12-27-2353 found that any limit from 30 to 200 cm/s2 removes the worst jolts compared with none. That was before the jerk limit and the follower, which do that job now.
- Decision: Claude suggests keeping 2 m/s2. Mir has not answered yet.
- Missing: nothing.
- Runs in the CSV: 319.
