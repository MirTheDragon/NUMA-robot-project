// Torque, jolt and power estimates for every joint, one control tick at a time.
//
// These are estimates from a simple model, good for comparing one gait with another:
//   - The feet on the ground carry the weight like springs (pressure() in kinematics.js).
//   - Each joint must hold up the ground force on its foot plus the weight and inertia of the leg
//     parts beyond it.
//   - Servos behave like DC motors: current follows torque, power is heat plus mechanical work.
//   - When the body speeds up or stops, the feet push it sideways, sharing that push like the weight.
//     It also shifts the weight towards the front or back feet.
// Left out: feet pushing against each other, the body bouncing or falling, gear friction (which
// helps a real servo hold still).
//
// Units: newton metres, watts, seconds. Positions arrive in centimetres.
import { bodyToPlanner } from './kinematics.js';

export const G = 9.81, RAD = Math.PI / 180;
export const KGCM = G / 100;          // 1 kg·cm in N·m
export const WINDOW = 3;              // ticks used for speeds and rates: 24 ms, enough to hide PWM rounding
const SHARE = [1 / 3, 1 / 3, 1 / 3];  // a leg's weight, split evenly over hip link, upper leg, lower leg
export const FLEX = 0.05;             // guess: seconds over which feet and frame soften a change of body speed
export const GRIP = 0.7;              // guess: friction between feet and floor
const IDLE_AMPS = 0.01;               // guess: per servo, standing idle

/**
 * Torque pulses. A short knock may be higher than a long push before it does damage, so a pulse is
 * judged by height and duration together:
 *   strength = time x (torque / limit - 1), added up while the torque is above the limit.
 * It crosses when the strength passes `shock` milliseconds. With 20 ms, twice the limit crosses
 * after 20 ms and 1.5 times the limit after 40 ms. Torque up to the limit never does.
 *
 * The limit is a share of the servo's stall torque, s.fine per joint type, on the servo's side of the
 * gears. Adds f.pulse[leg][joint]: { level (1 = at the limit), event: { from, peak (N·m), ms, level } }.
 * Returns the pulses that crossed at this tick as [{ leg, joint, pulse }]. The event keeps growing
 * until the torque drops, so its peak and duration are complete once the pulse is over.
 */
const CALM = Object.freeze({ level: 0 });
export function pulses(f, prev, s) {
  const dt = prev ? f.ms - prev.ms : 0, crossed = [];
  f.pulse = f.servoTorque.map((row, leg) => row.map((torque, joint) => {
    const was = prev?.pulse?.[leg][joint], limit = s.fine[joint] * s.stall[joint];
    if (torque <= limit) return CALM;
    // `event` is shared by all ticks of one pulse; `level` is kept per tick, for the chart.
    const event = was?.event ?? { from: f.ms, peak: 0, ms: 0, level: 0 };
    const level = (was?.level ?? 0) + dt * (torque / limit - 1) / s.shock;
    if (event.level < 1 && level >= 1) crossed.push({ leg, joint, pulse: event });
    event.peak = Math.max(event.peak, torque); event.ms += dt; event.level = level;
    return { level, event };
  }));
  return crossed;
}

const sub = (a, b) => a.map((v, k) => v - b[k]);
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
/** Turning force about `axis` through `at`, of a force [x, y, z] that works at point `on`. */
const moment = (axis, at, on, x, y, z) => { const a = on[0] - at[0], b = on[1] - at[1], c = on[2] - at[2]; return axis[0] * (b * z - c * y) + axis[1] * (c * x - a * z) + axis[2] * (a * y - b * x); };
const unit = a => { const l = Math.hypot(...a) || 1; return a.map(v => v / l); };

/**
 * Loads for tick `f`. `p1` and `p2` are the ticks WINDOW and 2 x WINDOW earlier (may be missing).
 * Torque is worked out at the joint. The gears between servo and joint divide it by the gear ratio
 * from the robot code and multiply the speed by it, so stall share, current and power use those
 * servo-side figures.
 *
 * `s` holds the settings: legWeight (kg), stall and amps (per joint type, at the servo), volts (also per joint type), speeds (deg/s).
 * f.push (N upward per foot) and f.shove ([x, y] N on the body, planner frame) must be set already. Adds to f: torque (joint N·m), servoTorque (N·m at the servo), jolt (N·m/s), jerk (deg/s³), watts per joint.
 */
export function loads(model, f, p1, p2, s) {
  // "Up" as seen from the tilted body.
  const zero = bodyToPlanner(f.body, [0, 0, 0])[2];
  const up = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(e => bodyToPlanner(f.body, e)[2] - zero);
  // The same for the sideways push on the body.
  const origin = bodyToPlanner(f.body, [0, 0, 0]), total = f.push.reduce((a, b) => a + b, 0) || 1;
  const shove = [[1, 0, 0], [0, 1, 0], [0, 0, 1]].map(e => { const q = bodyToPlanner(f.body, e); return (q[0] - origin[0]) * f.shove[0] + (q[1] - origin[1]) * f.shove[1]; });
  const dt = p1 ? (f.ms - p1.ms) / 1000 : 0, dt2 = p2 ? (p1.ms - p2.ms) / 1000 : 0;

  // Middle of each leg part, used for its weight and inertia.
  f.mids = f.legs.map(l => [0, 1, 2].map(k => l[k].map((v, a) => (v + l[k + 1][a]) / 2)));

  f.torque = f.legs.map((l, i) => {
    // Rotation axes in the body frame. The yaw axis is the leg frame's Z axis. The lift and knee axes
    // are square to the plane of the leg, pointing so that a positive torque increases the angle.
    const leg = model.legs[i], [t, ...e] = leg.frame;
    const yawAxis = leg.yawAxis ??= unit(e.map(v => v[2] - t[2]));
    const across = unit(cross(sub(l[1], l[0]), yawAxis));
    // Forces beyond each joint: ground push on the foot, then weight and inertia per leg part.
    // Part k lies beyond joint `joint` when k >= joint; the foot always does.
    const need = [0, 0, 0], add = (last, on, x, y, z) => { for (let joint = 0; joint <= last; joint++) need[joint] -= moment(joint ? across : yawAxis, l[joint], on, x, y, z) / 100; };
    const push = f.push[i], part = push / total;
    add(2, l[3], up[0] * push + shove[0] * part, up[1] * push + shove[1] * part, up[2] * push + shove[2] * part);
    for (let k = 0; k < 3; k++) {
      const mass = s.legWeight * SHARE[k], m = f.mids[i][k], a = p1?.mids[i][k], b = p2?.mids[i][k];
      const acc = v => dt && dt2 ? ((m[v] - a[v]) / dt - (a[v] - b[v]) / dt2) / ((dt + dt2) / 2) / 100 : 0;
      add(k, m, -mass * (G * up[0] + acc(0)), -mass * (G * up[1] + acc(1)), -mass * (G * up[2] + acc(2)));
    }
    return need;
  });

  const each = fn => f.torque.map((row, i) => row.map((_, k) => fn(i, k)));
  f.rate = each((i, k) => dt ? (f.joints[i][k] - p1.joints[i][k]) / dt : 0);                         // joint deg/s
  f.accel = each((i, k) => dt && p1.rate ? (f.rate[i][k] - p1.rate[i][k]) / dt : 0);                 // deg/s²
  f.jerk = each((i, k) => dt && p1.accel ? (f.accel[i][k] - p1.accel[i][k]) / dt : 0);               // deg/s³
  f.jolt = each((i, k) => dt ? (f.torque[i][k] - p1.torque[i][k]) / dt : 0);                         // N·m/s
  f.servoTorque = each((i, k) => Math.abs(f.torque[i][k] / model.legs[i].ratio[k]));                 // N·m, before the gears
  f.stall = each((i, k) => f.servoTorque[i][k] / s.stall[k]);                                        // share of stall torque
  f.watts = each((i, k) => {
    const ratio = Math.abs(model.legs[i].ratio[k]);
    const t = f.torque[i][k] / ratio / s.stall[k];                    // servo torque, as a share of stall
    const w = f.rate[i][k] * ratio / Math.min(s.speeds[k], 1e4);      // servo speed, as a share of no-load speed
    // Heat (t²) plus work (t x w). A servo cannot put energy back into the battery.
    return s.volts[k] * (Math.max(0, s.amps[k] * t * (t + w)) + IDLE_AMPS);
  });
  f.power = f.watts.flat().reduce((a, b) => a + b, 0);
}
