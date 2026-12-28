// What happens in each time step of the simulation: where the servos get to, how the robot stands and
// moves, and the loads. Nothing here touches the page, so that a Web Worker can run it too (player.js).
// app.js and player.js set `state` before they call analyse().
import { collisions, FOOT, servoDeg, servoMove, servoStep, bumpField, toJoint, legPoints, bodyToPlanner, toGround, settle, pressure, rigidMove } from './kinematics.js';
import { loads, pulses, G, WINDOW, FLEX, GRIP } from './load.js';
import { REAL_TRAVEL } from './calibration.js';

/** model: from the robot program. bumps: whether the cube bumps are there. See app.js for the others. */
export const state = { model: null, peaks: null, settings: null, speeds: [1e9, 1e9, 1e9], flatFloor: false, fieldFloor: false, bumps: true };

export const HIP_BEND = 5; // degrees the spring in the vertical hip bends before its stop
const TOUCH = 0.02;       // a foot carrying more than this share of the weight counts as standing

// Cube bumps on the flat floor: centre x, y, side length and height in cm. The robot starts at 0, 0
// facing +Y. The robot code has no ground sensing, so it does not know these are here.
export const BUMPS = [
  [-26, 75, 14, 2], [30, 95, 16, 3], [-6, 135, 18, 2.5], [38, 160, 14, 4],
  [-44, 170, 20, 3], [75, 40, 16, 2.5], [-80, 10, 18, 3], [20, -90, 16, 2],
];
const HIT = Math.sqrt(30000 * 0.25); // guess: a landing foot has 0.25 kg of lower leg behind it and gives 1 mm per 30 N
export const FINE = 8;         // tests work out loads this many times per 8 ms control tick: every 1 ms. The split screen does the same
const SPAN = 6;         // ms over which they take speeds and rates
const BUILDUP = 0.010;  // guess: seconds in which the push on a leg builds up, used with the small time steps
const REACTION = 0.008; // guess: seconds a servo needs to react, used with the small time steps
const floorHeight = ([x, y]) => {
  if (state.fieldFloor) return bumpField(x, y);
  if (state.flatFloor || !state.bumps) return 0;
  let h = 0;
  for (const [bx, by, side, top] of BUMPS) if (Math.abs(x - bx) < side / 2 && Math.abs(y - by) < side / 2) h = Math.max(h, top);
  return h;
};

/** Running statistics, all at zero. */
export const newPeaks = () => ({
  n: 0, foot: Array(6).fill(0), sumSq: Array(6).fill(0),                  // drift per foot
  lag: [0, 0, 0], need: [0, 0, 0],                                        // per joint type: lag, servo speed asked for
  torque: [0, 0, 0], stall: [0, 0, 0], jolt: [0, 0, 0], jerk: [0, 0, 0],  // per joint type: load
  knee: Array(6).fill(0), kneeJolt: Array(6).fill(0),                     // per knee
  servoTorque: [0, 0, 0], servoRate: [0, 0, 0],                           // per joint type, on the servo's side of the gears
  crossings: [],                                                          // torque pulses over the limit: { leg, joint, pulse }
  jointJoules: [0, 0, 0],                                                 // energy used per joint type
  joules: 0, secs: 0, cm: 0, watts: 0,                                    // energy used, time, distance, highest power
});

/** The servo angles the robot code asks for in tick `f`. */
const goals = f => state.model.legs.map(leg => leg.servo.map(s => servoDeg(state.model, f.pwm, s)));

/**
 * Top speed of every leg servo now, [down, up] in deg/s. A DC servo runs at its no-load speed without load and
 * stands still at its stall torque, in a straight line between those. A load that helps it along does not
 * make it faster. `last` is the tick before, with its torques worked out.
 */
function topSpeeds(last) {
  const { model, settings, speeds } = state;
  return model.legs.map((leg, i) => speeds.map((most, k) => {
    const load = settings.loaded && last?.torque ? last.torque[i][k] / leg.ratio[k] / settings.stall[k] : 0; // at the servo, as a share of stall
    return [most * Math.min(1, Math.max(0, 1 + load)), most * Math.min(1, Math.max(0, 1 - load))];
  }));
}

/**
 * Cut every control tick in `n` small time steps, so that short knocks show up in the loads. The robot
 * code itself still runs at its own rate: this only fills in how the servos get from one command to
 * the next, with a servo that needs time to speed up (servoStep).
 */
export function stepper(n, last = null) {
  const mix = (a, b, t) => a + (b - a) * t;
  let p = last, goal = last?.goal, servo = last?.servo.map(row => row.map(s => [s, 0])); // `last`: carry on from that tick
  return (f, before) => { // `before`: the last small step, for how loaded the servos are
    const top = topSpeeds(before), from = goal ?? goals(f), out = [], first = !p; goal = goals(f); p ??= f; servo ??= goal.map(row => row.map(g => [g, 0]));
    for (let j = first ? n : 1; j <= n; j++) {
      const t = j / n, dt = (f.ms - p.ms) / n / 1000, now = goal.map((row, i) => row.map((g, a) => mix(from[i][a], g, t)));
      servo = servo.map((row, i) => row.map((s, a) => servoStep(s, now[i][a], top[i][a], REACTION, dt)));
      out.push({ ...f, ms: mix(p.ms, f.ms, t), body: f.body.map((v, a) => mix(p.body[a], v, t)), goal: now, servo: servo.map(row => row.map(s => s[0])),
        feet: f.feet.map((q, i) => ({ ...q, p: q.p.map((v, a) => mix(p.feet[i].p[a], v, t)) })) });
    }
    p = f;
    return out;
  };
}
/** Work out tick i of a list with n small steps per control tick. */
export const analyseStep = (all, i, n) => { const w = n > 1 ? Math.max(1, Math.round(SPAN * n / 8)) : WINDOW; analyse(all[i], all[i - 1], all[i - 12 * n], all[i - w], all[i - 2 * w]); };

// Limits for bad footing.
const MAX_MISS = 1;      // cm between where the code wants a foot and the closest its joints can bring it
const MAX_BEND = 165;    // degrees between the upper and lower leg; 180 is a straight leg
const IDLE_PUSH = 1;     // N, a foot on the ground that carries less than this does nothing...
const IDLE_TIME = 0.25;  // ...and is reported after this many seconds, so a normal landing is not

/** Angle in the knee between the upper and lower leg: small is folded tight, 180 is straight. */
export function kneeBend([, hip, knee, foot]) {
  const a = hip[0] - knee[0], b = hip[1] - knee[1], c = hip[2] - knee[2], x = foot[0] - knee[0], y = foot[1] - knee[1], z = foot[2] - knee[2];
  return Math.acos((a * x + b * y + c * z) / Math.sqrt((a * a + b * b + c * c) * (x * x + y * y + z * z))) * 180 / Math.PI;
}
const apart = (a, b) => { const x = a[0] - b[0], y = a[1] - b[1], z = a[2] - b[2]; return Math.sqrt(x * x + y * y + z * z); };

/** How often the footing was bad in these ticks: % of the time for each fault, any leg. */
export const FAULTS = ['out of reach', 'overstretched', 'end of travel', 'carries nothing'];
export function footing(ticks) {
  const share = test => ticks.filter(test).length / ticks.length * 100;
  return { ...Object.fromEntries(FAULTS.map(name => [name, share(f => f.bad.includes(name))])),
    'on its belly': share(f => f.belly), 'fewer than 3 feet': share(f => f.down.filter(Boolean).length < 3), 'legs touch': share(f => f.touches.length),
    gap: Math.min(...ticks.map(f => f.gap)),
    slip: [...ticks.map(f => f.slip)].sort((a, b) => a - b)[Math.floor((ticks.length - 1) * 0.99)] };
}

/** Fill in everything the page shows for tick `f`, given the tick before it. */
export function analyse(f, prev, older, p1, p2) {
  const { model, peaks, settings } = state;
  const dt = prev ? Math.max(0, f.ms - prev.ms) / 1000 : 0;

  // --- Servos. `goal` is what the robot code commanded, `servo` is where a real servo has got to.
  // Ticks from smallSteps() have both already.
  f.goal ??= goals(f);
  if (!f.servo) { const top = topSpeeds(prev); f.servo = prev ? f.goal.map((g, i) => g.map((d, k) => servoMove(prev.servo[i][k], d, top[i][k][d > prev.servo[i][k] ? 1 : 0], dt))) : f.goal; }

  // --- Joint angles and leg positions, both as commanded and as reached.
  const joints = servo => servo.map((s, i) => s.map((d, k) => toJoint(model.legs[i], k, d)));
  f.wanted = joints(f.goal); f.joints = joints(f.servo);
  f.ghost = f.wanted.map((a, i) => legPoints(model, i, a));
  f.legs = f.joints.map((a, i) => legPoints(model, i, a));
  f.tips = f.legs.map(l => bodyToPlanner(f.body, l[3]));

  // --- Drift: distance between the foot the code asked for and the foot the servos reached.
  f.drift = f.legs.map((l, i) => apart(l[3], f.ghost[i][3]));
  // --- IK error: how far even the commanded pose is from the planner's target. This is non-zero
  //     when the target is out of reach or a servo limit cuts the angle short.
  f.ikError = f.ghost.map((l, i) => apart(bodyToPlanner(f.body, l[3]), f.feet[i].p));
  f.atLimit = f.goal.map((g, i) => g.map((d, k) => { const [b, c] = model.legs[i].servo[k], s = model.servos[b][c]; return Math.abs(d) >= s.span / 2 - 0.25; }));

  peaks.n++;
  f.drift.forEach((d, i) => { peaks.foot[i] = Math.max(peaks.foot[i], d); peaks.sumSq[i] += d * d; });
  for (let k = 0; k < 3; k++) for (let i = 0; i < 6; i++) {
    peaks.lag[k] = Math.max(peaks.lag[k], Math.abs(f.wanted[i][k] - f.joints[i][k]));
    // Servo speed the code is asking for, over about 100 ms so PWM rounding does not dominate.
    if (older && f.ms > older.ms) peaks.need[k] = Math.max(peaks.need[k], Math.abs(f.goal[i][k] - older.goal[i][k]) / (f.ms - older.ms) * 1000);
  }

  // --- Standing: rest the robot on whichever feet or belly corners touch the ground first.
  const pose = prev ? prev.pose : { x: 0, y: 0, yaw: 0 };
  const corners = model.legs.map(leg => {
    const t = Math.atan2(leg.axis[1], leg.axis[0]);
    return bodyToPlanner(f.body, [model.body.radius * Math.cos(t), model.body.radius * Math.sin(t), model.body.bottom]);
  });
  const points = [...f.tips, ...corners].map(p => [...p, floorHeight(toGround(pose, p[0], p[1]))]);
  // The weight sits halfway down the body, so it moves along when the body shifts or tilts.
  const [cx, cy, cz] = bodyToPlanner(f.body, [0, 0, model.body.bottom / 2]);
  const from = (list, x, y) => list.map(p => [p[0] - x, p[1] - y, ...p.slice(2)]);
  const plane = settle(from(points, cx, cy));
  const rest = plane ? [plane[0] - plane[1] * cx - plane[2] * cy, plane[1], plane[2]] : prev?.rest ?? [0, 0, 0];
  // Ease into the new resting pose over about 40 ms, so stepping off a bump is a drop, not a jump.
  const ease = prev ? 1 - Math.exp(-dt / 0.04) : 1;
  f.rest = prev ? prev.rest.map((v, k) => v + (rest[k] - v) * ease) : rest;
  // Speeding up or stopping moves the weight: the balance point shifts by acceleration x height / g.
  const push = prev ? prev.accelBody : [0, 0], height = Math.max(0, cz + rest[0]);
  const [bx, by] = push.map((a, k) => (k ? cy : cx) - a / 100 * height / G);
  const share = pressure(from(points, bx, by), [rest[0] + rest[1] * bx + rest[2] * by, rest[1], rest[2]], settings.sag);
  f.shove = push.map(a => settings.weight * a / 100);
  // The dampers let the load move from one leg to another gradually.
  f.share = prev?.share && settings.damping ? share.map((v, i) => prev.share[i] + (v - prev.share[i]) * (1 - Math.exp(-dt / settings.damping))) : share;
  f.push = f.share.slice(0, 6).map(v => v * settings.weight * G);
  f.down = f.tips.map((_, i) => share[i] > TOUCH);
  f.belly = share.slice(6).some(v => v > TOUCH);
  // How fast each foot was dropping when it touched the floor (cm/s), 0 at any other moment.
  f.landing = f.tips.map((t, i) => prev && f.down[i] && !prev.down[i] && dt > 0 ? Math.max(0, (prev.tips[i][2] - t[2]) / dt) : 0);

  // --- Travel: planted feet stay put on the ground, so the body moves opposite to them.
  const planted = from => f.tips.map((t, i) => [from.tips[i], t]).filter((_, i) => f.down[i] && from.down[i]);
  f.pose = { ...pose }; f.slip = 0; f.speed = 0;
  f.velocity = prev ? prev.velocity : [0, 0]; f.soft = prev ? prev.soft : [0, 0]; f.accelBody = [0, 0];
  if (prev && dt > 0) {
    const feet = planted(prev), m = rigidMove(feet), c = Math.cos(-m.yaw), s = Math.sin(-m.yaw);
    const [x, y] = toGround(pose, -(c * m.x - s * m.y), -(s * m.x + c * m.y));
    f.pose = { x, y, yaw: pose.yaw - m.yaw };
    // Body speed as softened by the give in feet and frame, and from that its acceleration (cm/s²).
    // Friction caps how hard the feet can push.
    if (feet.length) f.velocity = [-(c * m.x - s * m.y) / dt, -(s * m.x + c * m.y) / dt];
    const mix = 1 - Math.exp(-dt / FLEX);
    f.soft = prev.soft.map((v, k) => v + (f.velocity[k] - v) * mix);
    const a = f.soft.map((v, k) => (v - prev.soft[k]) / dt), cap = GRIP * G * 100 / Math.max(GRIP * G * 100, Math.hypot(...a));
    f.accelBody = a.map(v => v * cap);
    // A push needs a moment to build up through the leg. Coarse ticks hide that, small steps would not.
    if (dt < 0.005) f.accelBody = f.accelBody.map((v, k) => prev.accelBody[k] + (v - prev.accelBody[k]) * (1 - Math.exp(-dt / BUILDUP)));
  }
  if (older && f.ms > older.ms) {
    const secs = (f.ms - older.ms) / 1000;
    f.slip = rigidMove(planted(older)).slip / secs;
    f.speed = Math.hypot(f.pose.x - older.pose.x, f.pose.y - older.pose.y) / secs;
  }

  // --- Bad footing. What is wrong with each leg now, or '' when it stands or swings as it should.
  f.idle = f.feet.map(({ p, up }, i) => !up && p[2] < 0.05 && f.push[i] < IDLE_PUSH ? (prev?.idle[i] ?? 0) + dt : 0);
  f.bad = f.legs.map((l, i) => {
    if (f.ikError[i] > MAX_MISS && f.feet[i].p[2] < 0.5) return 'out of reach'; // a lifted foot that stays low does no harm
    if (kneeBend(l) > MAX_BEND) return 'overstretched';
    if (f.down[i] && f.atLimit[i].some(Boolean)) return 'end of travel';
    return f.idle[i] > IDLE_TIME ? 'carries nothing' : '';
  });
  // Do two legs touch each other, or a leg the body?
  const near = collisions(model, f.legs); f.gap = near.gap; f.touches = near.touches;
  f.unsupported = f.belly || f.down.filter(Boolean).length < 3; // on its belly, or tipping over two feet

  // --- The hit on the knee when a foot lands (N·m), on top of the steady load. See HIT.
  f.hit = f.legs.map((l, i) => f.landing[i] / 100 * HIT * Math.hypot(l[3][0] - l[2][0], l[3][1] - l[2][1]) / 100);

  // --- Loads, from the ground contacts found above.
  loads(model, f, p1, p2, settings);
  f.bend = f.torque.map(row => Math.abs(row[1]) / settings.hipStop * HIP_BEND); // degrees the thigh bends; past 5 it hits the stop
  const top = (list, k, v) => list[k] = Math.max(list[k], Math.abs(v));
  peaks.crossings.push(...pulses(f, prev, settings));
  if (p2) for (let i = 0; i < 6; i++) {
    for (let k = 0; k < 3; k++) { top(peaks.servoTorque, k, f.servoTorque[i][k]); top(peaks.servoRate, k, f.rate[i][k] * model.legs[i].ratio[k]); }
    for (let k = 0; k < 3; k++) { top(peaks.torque, k, f.torque[i][k]); top(peaks.stall, k, f.stall[i][k]); top(peaks.jolt, k, f.jolt[i][k]); top(peaks.jerk, k, f.jerk[i][k]); }
    top(peaks.knee, i, f.torque[i][2]); top(peaks.kneeJolt, i, f.jolt[i][2]);
  }
  f.watts.forEach(row => row.forEach((w, k) => peaks.jointJoules[k] += w * dt));
  peaks.joules += f.power * dt; peaks.secs += dt; peaks.watts = Math.max(peaks.watts, f.power);
  if (prev) peaks.cm += Math.hypot(f.pose.x - prev.pose.x, f.pose.y - prev.pose.y);
}

/** Work out what the page needs beyond the numbers the robot program sent. */
export function prepareModel(m) {
  // Joints whose real travel has been measured use that instead of what the code assumes.
  for (const board of m.servos) for (const s of board) for (const [name, travel] of Object.entries(REAL_TRAVEL)) if (travel && s.name.endsWith(name)) s.span = travel;
  // Direction each leg points in, used to place the hexagon's corners.
  for (const leg of m.legs) { const [t, ex, ey, ez] = leg.frame; const d = [ex, ey, ez].map(e => -e.reduce((s, v, k) => s + (v - t[k]) * t[k], 0)); leg.axis = [d[0], d[1]]; }
}

