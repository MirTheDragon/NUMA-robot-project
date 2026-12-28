// The maths behind the view. Nothing here is drawn; app.js calls these for every control tick.
//
// The robot code runs the inverse kinematics (foot position to joint angles). This file goes the
// other way, from the PWM counts sent to the servo boards back to joint angles and joint
// positions. Every dimension comes from the "model" message, which telemetry.cpp reads out of the
// compiled robot code, so changing a length or an offset in the code changes the robot here too.
//
// Units: centimetres and degrees. Axes: +X right, +Y forward, +Z up.
//
// Three frames are used:
//   body     fixed to the robot body
//   planner  the robot code's "world": the body stays above x=y=0 and planted feet slide under it
//   ground   the real floor, which the robot travels across

const RAD = Math.PI / 180;
const rotZ = ([x, y, z], a) => { const c = Math.cos(a), s = Math.sin(a); return [c * x - s * y, s * x + c * y, z]; };
const rotY = ([x, y, z], a) => { const c = Math.cos(a), s = Math.sin(a); return [c * x + s * z, y, -s * x + c * z]; };

// ---------------- servos ----------------

/** Angle a servo is told to go to: its pulse range maps onto its physical span, centred on 0. */
export function servoDeg(model, pwm, [board, ch]) {
  const cfg = model.servos[board][ch];
  const us = pwm[board][ch] / 4096 * 1e6 / model.freq[board];
  return ((us - cfg.us[0]) / (cfg.us[1] - cfg.us[0]) - 0.5) * cfg.span;
}

/**
 * Speed-limited servo: move from `at` towards `goal`, by at most `degPerSec` for `dt` seconds.
 * This is the whole servo model. It has no load, inertia or overshoot.
 */
export function servoMove(at, goal, degPerSec, dt) {
  const step = degPerSec * dt;
  return at + Math.max(-step, Math.min(step, goal - at));
}

/**
 * One small time step of a servo that has mass: it speeds up and brakes instead of jumping to its top
 * speed. Behaves like a critically damped spring towards `goal` with reaction time `tau` (seconds).
 * Takes and returns [angle, speed]. `down` and `up` are the top speeds each way: a loaded servo is slower.
 */
export function servoStep([at, speed], goal, [down, up], tau, dt) {
  const accel = (goal - at) / (tau * tau) - 2 * speed / tau;
  const next = Math.max(-down, Math.min(up, speed + accel * dt));
  return [at + next * dt, next];
}

/** Small bumps all over the floor of the benchmark, the same ones every time: height in cm at x, y. */
export const BUMP = { cell: 14, side: 9, height: 0.5, share: 0.5, clear: 45 }; // cm; share of cells with a bump
export const hasBump = (i, j) => {
  const { cell, share, clear } = BUMP;
  if (Math.hypot((i + 0.5) * cell, (j + 0.5) * cell) < clear) return false; // the robot starts on flat floor
  const n = Math.sin(i * 127.1 + j * 311.7) * 43758.5453;                   // a fixed "random" number per cell
  return n - Math.floor(n) < share;
};
export function bumpField(x, y) {
  const { cell, side, height } = BUMP, i = Math.floor(x / cell), j = Math.floor(y / cell);
  // How far outside the bump the middle of the round foot is. It climbs the edge gradually, as a ball
  // does: `ball` is its radius. Without this a foot would jump up in no time, a knock of any size.
  const ball = FOOT, out = Math.hypot(Math.max(0, Math.abs(x - (i + 0.5) * cell) - side / 2), Math.max(0, Math.abs(y - (j + 0.5) * cell) - side / 2));
  if (out >= ball || !hasBump(i, j)) return 0;
  return Math.max(0, height - ball + Math.sqrt(ball * ball - out * out));
}

/** Servo shaft angle to joint angle, undoing ThreePointLeg::solveIK step 9 (offset and gear ratio). */
export const toJoint = (leg, k, servo) => servo / leg.ratio[k] + leg.offset[k] / RAD;

/** Joint range between the servo's shortest and longest pulse: [min, max]. */
export function jointRange(model, i, k) {
  const leg = model.legs[i], [board, ch] = leg.servo[k], half = model.servos[board][ch].span / 2;
  return [toJoint(leg, k, -half), toJoint(leg, k, half)].sort((a, b) => a - b);
}

// ---------------- skeleton ----------------

/**
 * Leg frame to body frame: the inverse of ThreePointLeg::bodyToLegCoords plus the hip plane height, as three
 * rows [x, y, z, shift]. leg.frame holds where the code's transform sends the origin and the three unit axes.
 * Worked out once per leg: this runs for every small time step.
 */
function legRows(model, leg) {
  const [t, ...axes] = leg.frame;
  return leg.rows = axes.map((e, r) => { const a = e.map((v, k) => v - t[k]); return [...a, -(a[0] * t[0] + a[1] * t[1] + a[2] * t[2]) + (r === 2 ? model.body.hipPlane : 0)]; });
}

/** Forward kinematics for one leg. Returns [hip yaw axis, hip lift axis, knee, foot] in the body frame. */
export function legPoints(model, i, [yaw, lift, knee]) {
  const leg = model.legs[i], v = lift * RAD, [X, Y, Z] = leg.rows ?? legRows(model, leg), c = Math.cos(yaw * RAD), s = Math.sin(yaw * RAD);
  // The knee angle is measured inside the joint, so 180 degrees is a straight leg.
  const shin = v + knee * RAD - Math.PI;
  // `out` is how far along the leg, `z` how high
  const at = (out, z) => { const x = out * c, y = out * s; return [X[0] * x + X[1] * y + X[2] * z + X[3], Y[0] * x + Y[1] * y + Y[2] * z + Y[3], Z[0] * x + Z[1] * y + Z[2] * z + Z[3]]; };
  const out = leg.coxa + leg.femur * Math.cos(v), z = leg.femur * Math.sin(v);
  return [at(0, 0), at(leg.coxa, 0), at(out, z), at(out + leg.tibia * Math.cos(shin), z + leg.tibia * Math.sin(shin))];
}

/** Body frame to planner frame: the inverse of RobotBody::worldToBodyCoords. */
let turnOf = null, T = null; // the rotation of the last body pose: it is used for some thirty points in a row
export function bodyToPlanner(body, p) {
  if (body !== turnOf) {
    const [, , , heading, azimuth, polar] = body;
    T = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(e => rotZ(rotY(rotZ(e, -azimuth * RAD), polar * RAD), (azimuth + heading) * RAD)); turnOf = body;
  }
  const [a, b, c] = T;
  return [a[0] * p[0] + b[0] * p[1] + c[0] * p[2] + body[0], a[1] * p[0] + b[1] * p[1] + c[1] * p[2] + body[1], a[2] * p[0] + b[2] * p[1] + c[2] * p[2] + body[2]];
}

// ---------------- leg shapes and collisions ----------------

/** Radius in cm of the bones (25 mm thick), the knee balls (50 mm) and the foot balls (35 mm). */
export const BONE = 1.25, KNEE = 2.5, FOOT = 1.75;

/** The middle of the foot ball: its lowest point is the foot position in the code, so it sits up the shin. */
export function footCentre(knee, tip) { const x = knee[0] - tip[0], y = knee[1] - tip[1], z = knee[2] - tip[2], k = FOOT / Math.sqrt(x * x + y * y + z * z); return [tip[0] + x * k, tip[1] + y * k, tip[2] + z * k]; }

const SIDES = [0, 1, 2, 3, 4, 5].map(k => k * Math.PI / 3); // directions of the six sides of the body

/** Shortest distance between the line pieces p-q and r-s. */
function between(p, q, r, s) {
  const ux = q[0] - p[0], uy = q[1] - p[1], uz = q[2] - p[2], vx = s[0] - r[0], vy = s[1] - r[1], vz = s[2] - r[2], wx = p[0] - r[0], wy = p[1] - r[1], wz = p[2] - r[2];
  const a = ux * ux + uy * uy + uz * uz, b = ux * vx + uy * vy + uz * vz, c = vx * vx + vy * vy + vz * vz, d = ux * wx + uy * wy + uz * wz, e = vx * wx + vy * wy + vz * wz;
  const clamp = v => v < 0 ? 0 : v > 1 ? 1 : v, D = a * c - b * b;
  let m = D > 1e-9 ? clamp((b * e - c * d) / D) : 0, n = c > 1e-9 ? clamp((b * m + e) / c) : 0;
  m = a > 1e-9 ? clamp((b * n - d) / a) : 0;
  const x = wx + m * ux - n * vx, y = wy + m * uy - n * vy, z = wz + m * uz - n * vz;
  return Math.sqrt(x * x + y * y + z * z);
}

/**
 * How close the legs come to each other and to the body, for the leg positions `legs` in the body frame.
 * Only neighbours can meet. Returns { gap, touches }: the smallest gap in cm (negative: they overlap), and
 * every touch as [leg, part, other leg or -1 for the body, its part].
 */
export function collisions(model, legs) {
  const parts = legs.map(([, hip, knee, tip]) => { const foot = footCentre(knee, tip); return [['upper leg', hip, knee, BONE], ['lower leg', knee, foot, BONE], ['knee', knee, knee, KNEE], ['foot', foot, foot, FOOT]]; });
  let gap = 99; const touches = [];
  // The body is a hexagon that widens from its bottom to the hips, with a corner at each leg.
  const { radius, bottom, hipPlane } = model.body, top = hipPlane + 3, half = Math.cos(Math.PI / 6), wide = Math.hypot(legs[0][0][0], legs[0][0][1]), start = Math.atan2(legs[0][0][1], legs[0][0][0]) + Math.PI / 6;
  const sides = SIDES.map(a => [Math.cos(start + a), Math.sin(start + a)]);
  for (let i = 0; i < 6; i++) {
    const j = (i + 1) % 6;
    let least = 99, which = null;
    for (const [m, p, q, a] of parts[i]) for (const [n, r, s, b] of parts[j]) { const d = between(p, q, r, s) - a - b; if (d < least) { least = d; which = [i, m, j, n]; } }
    if (least < 0) touches.push(which);
    if (least < gap) gap = least;
    // Against the body. The first third of the upper leg is left out, it is always close.
    least = 99;
    for (const [m, p, q, a] of parts[i]) for (let t = m === 'upper leg' ? 0.34 : 0; t <= 1; t += p === q ? 2 : 0.165) {
      const x = p[0] + (q[0] - p[0]) * t, y = p[1] + (q[1] - p[1]) * t, z = p[2] + (q[2] - p[2]) * t;
      let d = Math.max(z - top, bottom - z); const side = (radius + (wide - radius) * Math.max(0, Math.min(1, (z - bottom) / (top - bottom)))) * half;
      for (let k = 0; k < 6; k++) { const e = x * sides[k][0] + y * sides[k][1] - side; if (e > d) d = e; }
      if (d - a < least) { least = d - a; which = [i, m, -1, 'body']; }
    }
    if (least < 0) touches.push(which);
    if (least < gap) gap = least;
  }
  return { gap, touches };
}

// ---------------- standing on the ground ----------------

/** Planner frame to ground frame (flat position only), given where the robot has travelled to. */
export function toGround(pose, x, y) {
  const c = Math.cos(pose.yaw), s = Math.sin(pose.yaw);
  return [pose.x + c * x - s * y, pose.y + s * x + c * y];
}

/**
 * How the robot comes to rest. Each support point is [x, y, z, floor height below it].
 * Returns [z, a, b]: every point is raised by z + a*x + b*y.
 *
 * A body at rest sits on three points whose triangle contains its centre of mass (taken as the body
 * centre), with no other point below the floor. With at most 12 points it is quick to try them all.
 */
export function settle(points) {
  const n = points.length;
  for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) for (let k = j + 1; k < n; k++) {
    const [p, q, r] = [points[i], points[j], points[k]];
    const area = (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
    if (Math.abs(area) < 1) continue;
    // Barycentric weights of the origin: all positive means the triangle holds the centre of mass.
    const wp = (q[0] * r[1] - q[1] * r[0]) / area, wq = (r[0] * p[1] - r[1] * p[0]) / area, wr = 1 - wp - wq;
    if (wp < 0 || wq < 0 || wr < 0) continue;
    // The plane through the three lifts that put these points exactly on the floor.
    const lp = p[3] - p[2], lq = q[3] - q[2], lr = r[3] - r[2];
    const a = ((lq - lp) * (r[1] - p[1]) - (lr - lp) * (q[1] - p[1])) / area;
    const b = ((lr - lp) * (q[0] - p[0]) - (lq - lp) * (r[0] - p[0])) / area;
    const z = wp * lp + wq * lq + wr * lr;
    if (points.every(s => s[2] + z + a * s[0] + b * s[1] >= s[3] - 1e-3)) return [z, a, b];
  }
  return null;
}

/**
 * Share the weight over springy contacts. Feet, legs and frame all give a little, so a foot takes
 * its load gradually as it presses into the floor: a slow landing loads the leg slowly.
 *
 * `points` as for settle(); `rest` is its answer, used as the starting guess. `sag` is how far (cm)
 * one point gives under the whole weight. Returns each point's share of the weight, adding up to 1.
 */
export function pressure(points, rest, sag) {
  // Find the body height and lean [z, a, b] where the springs balance the weight around the centre.
  let [z, a, b] = [rest[0] - sag / 3, rest[1], rest[2]];
  const press = () => points.map(p => Math.max(0, p[3] - (p[2] + z + a * p[0] + b * p[1])) / sag);
  for (let round = 0; round < 30; round++) {
    const f = press();
    let n = 1e-9, sx = 0, sy = 0, xx = 1e-6, xy = 0, yy = 1e-6, r0 = -1, r1 = 0, r2 = 0;
    points.forEach(([x, y], i) => { if (f[i] > 0) { n++; sx += x; sy += y; xx += x * x; xy += x * y; yy += y * y; r0 += f[i]; r1 += f[i] * x; r2 += f[i] * y; } });
    if (Math.abs(r0) < 1e-6 && Math.abs(r1) < 1e-5 && Math.abs(r2) < 1e-5) break;
    // Newton step: solve the symmetric 3 x 3 system by Cramer's rule.
    const det = n * (xx * yy - xy * xy) - sx * (sx * yy - xy * sy) + sy * (sx * xy - xx * sy);
    const dz = (r0 * (xx * yy - xy * xy) - sx * (r1 * yy - xy * r2) + sy * (r1 * xy - xx * r2)) / det;
    const da = (n * (r1 * yy - r2 * xy) - r0 * (sx * yy - xy * sy) + sy * (sx * r2 - r1 * sy)) / det;
    const db = (n * (xx * r2 - xy * r1) - sx * (sx * r2 - r1 * sy) + r0 * (sx * xy - xx * sy)) / det;
    // Never move more than one sag at a time, so contacts are not skipped over.
    const move = Math.max(...points.map(q => Math.abs(dz + da * q[0] + db * q[1]))) * sag, k = sag * Math.min(1, sag / (move || 1));
    z += dz * k; a += da * k; b += db * k;
  }
  const f = press(), sum = f.reduce((s, v) => s + v, 0) || 1;
  return f.map(v => v / sum);
}

/**
 * Planar motion of the planted feet between two moments, as the rigid move that fits them best.
 * `pairs` is [[before, after], ...]. The robot travels by the opposite of this move. `slip` is the
 * largest distance any foot is away from that move, which on the real robot is scrubbing the floor.
 */
export function rigidMove(pairs) {
  if (!pairs.length) return { yaw: 0, x: 0, y: 0, slip: 0 };
  const mean = k => pairs.reduce((s, p) => [s[0] + p[k][0] / pairs.length, s[1] + p[k][1] / pairs.length], [0, 0]);
  const a0 = mean(0), b0 = mean(1);
  let cross = 0, dot = 0;
  for (const [a, b] of pairs) {
    const ax = a[0] - a0[0], ay = a[1] - a0[1], bx = b[0] - b0[0], by = b[1] - b0[1];
    cross += ax * by - ay * bx; dot += ax * bx + ay * by;
  }
  const yaw = pairs.length > 1 ? Math.atan2(cross, dot) : 0, c = Math.cos(yaw), s = Math.sin(yaw);
  const x = b0[0] - (c * a0[0] - s * a0[1]), y = b0[1] - (s * a0[0] + c * a0[1]);
  const slip = Math.max(...pairs.map(([a, b]) => Math.hypot(c * a[0] - s * a[1] + x - b[0], s * a[0] + c * a[1] + y - b[1])));
  return { yaw, x, y, slip };
}
