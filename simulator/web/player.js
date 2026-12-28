// Works out the walks of one split screen tile ahead of time, on a processor core of its own, so that the
// page only has to draw. Physics in small steps of 1 ms; one record per 8 ms control tick goes to the page.
//
// In:  { jobs, repeat, settings, speeds } to start, then { shown } now and then: how far the page has got.
// Out: lists of records. { model, job, clock } when another robot program takes over, { error, clock } when
//      one did not run, else a tick with what the 3D view needs. { over } at the end. `clock` is robot time
//      in ms, counted through all walks.
import { state, FINE, stepper, analyseStep, prepareModel, newPeaks } from './physics.js';

const AHEAD = 20000;   // ms of robot time to work out before it is shown
const FULL_WATTS = 60; // what counts as 100% for the power of all leg servos together
const wait = ms => new Promise(r => setTimeout(r, ms));
let shown = 0, clock = 0, frames = [], batch = [];

/** Start a robot program. It runs until its output is no longer read. */
async function open(job) {
  const reply = await fetch('/tour?' + new URLSearchParams({ ref: job.ref, tests: JSON.stringify(job.tests.map(x => x.options)) }));
  if (!reply.ok) throw new Error(await reply.text());
  return reply.body.pipeThrough(new TextDecoderStream()).getReader();
}

/** What the page needs of one control tick. `small` are its small steps: the bars get the highest of them. */
const most = (rows, k) => Math.max(...rows.map(row => row[k]));
function record(f, small) {
  const { settings: s, model } = state, limit = k => s.fine[k] * s.stall[k], knee = limit(2) * Math.abs(model.legs[0].ratio[2]);
  const bars = [0, 0, 0, 0, 0];
  for (const x of small) [most(x.servoTorque, 2) / limit(2), Math.max(...x.hit) / knee, most(x.servoTorque, 1) / limit(1), most(x.servoTorque, 0) / limit(0), x.power / FULL_WATTS].forEach((v, k) => bars[k] = Math.max(bars[k], v));
  const x = small.at(-1), touch = small.find(y => y.touches.length)?.touches ?? [];
  return { clock: clock += 8, ms: x.ms, n: f.n, part: f.part, drawing: f.drawing, pwm: f.pwm, pose: x.pose, rest: x.rest, body: x.body, legs: x.legs, ghost: x.ghost, stall: x.stall, bad: x.bad, touches: touch, feet: x.feet, tips: x.tips, bars };
}
let step = null;
async function show(f) {
  const small = step(f, frames.at(-1));
  for (const x of small) { frames.push(x); analyseStep(frames, frames.length - 1, FINE); }
  if (frames.length > 100 * FINE) frames.splice(0, 80 * FINE); // enough is left for the speeds
  batch.push(record(f, small));
  if (batch.length >= 50) { postMessage(batch); batch = []; while (clock - shown > AHEAD) await wait(20); }
}

/** Go on as the first tick of another walk: same place, and in half a second an easy change of pose. */
const mix = (a, b, k) => typeof b === 'number' ? (typeof a === 'number' ? a + (b - a) * k : b) : Array.isArray(b) ? b.map((v, i) => mix(a?.[i], v, k))
  : b && typeof b === 'object' ? Object.fromEntries(Object.entries(b).map(([key, v]) => [key, mix(a?.[key], v, k)])) : b;
async function takeOver(first) {
  const last = frames.at(-1); state.peaks = newPeaks();
  if (!last) { step = stepper(FINE); return; }
  frames = [{ ...last, ms: first.ms - 63 * 8 }]; step = stepper(FINE, frames[0]);
  for (let i = 0; i < 62; i++) {
    const k = (i + 1) / 63, f = { ...first, ms: first.ms - (62 - i) * 8, drawing: null };
    for (const key of ['pwm', 'body', 'feet']) f[key] = mix(last[key], first[key], k * k * (3 - 2 * k));
    await show(f);
  }
}

async function run({ jobs, repeat, settings, speeds }) {
  Object.assign(state, { settings, speeds, flatFloor: true, fieldFloor: true });
  let next = open(jobs[0]);
  for (let i = 0; i < jobs.length || repeat; i++) {
    const now = next, job = i % jobs.length;
    try {
      const reader = await now; let rest = '', part = null, drawing = null, parts = [], started = false;
      next = i + 1 < jobs.length || repeat ? open(jobs[(i + 1) % jobs.length]) : null; next?.catch(() => {});
      for (;;) {
        const { value, done } = await reader.read();
        if (done) break;
        const lines = (rest + value).split('\n'); rest = lines.pop();
        for (const line of lines) {
          const m = JSON.parse(line);
          if (m.t === 'parts') parts = m.parts;
          else if (m.t === 'model') { prepareModel(m); state.model = m; batch.push({ clock, model: m, job }); }
          else if (m.t === 'mark') part = parts[m.n];
          else if (m.t === 'face') drawing = m.c;
          else if (m.t === 'tick' && part) { m.part = part; m.drawing = drawing; drawing = null; if (!started) { started = true; await takeOver(m); } await show(m); }
        }
      }
    } catch (e) { batch.push({ clock, error: e.message }); postMessage(batch); batch = []; await wait(3000); next ??= open(jobs[(i + 1) % jobs.length]); }
  }
  postMessage(batch); postMessage({ over: true });
}
onmessage = e => { if (e.data.jobs) run(e.data); else shown = e.data.shown; };
