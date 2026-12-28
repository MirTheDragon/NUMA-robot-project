// Runs a list of tests for the pivot and stance report, spread over browser tabs. From the console:
// (await import('/tune.js')).run([['name', { route: 'benchmark', ref: 'abc', ... }], ...]), then look at window.done.
const KGCM = 0.0980665;
const mean = list => list.reduce((a, b) => a + b, 0) / list.length;
const top = list => [...list].sort((a, b) => a - b)[Math.floor(0.98 * (list.length - 1))];
const LEGS = [0, 1, 2, 3, 4, 5];
/** Loads (% of the limit) of each leg, knee angles and footing in these ticks. */
function measure(ticks) {
  const some = ticks.filter((_, i) => i % 10 === 0), knees = some.map(f => f.legs.map(sim.kneeBend));
  return {
    hip: LEGS.map(l => top(ticks.map(f => Math.abs(f.servoTorque[l][1]))) / KGCM / 30 * 100),
    knee: LEGS.map(l => top(ticks.map(f => Math.abs(f.servoTorque[l][2]))) / KGCM / 22.5 * 100),
    fold: LEGS.map(l => Math.min(...knees.map(k => k[l]))), stretch: Math.max(...knees.flat()),
    spread: mean(knees.map(k => Math.max(...k) - Math.min(...k))),
    push: LEGS.map(l => mean(ticks.map(f => f.push[l]))), foot: sim.footing(ticks),
  };
}
export async function run(jobs) {
  window.done = {}; window.left = jobs.length;
  const work = async () => {
    for (let job; (job = jobs.shift());) {
      const [name, options] = job;
      try {
        const r = sim.analyseRoute(await sim.fetchRoute(options)), parts = r.sections.map((s, k) => [s.name, sim.part(r, k)]);
        if (options.route === 'looking') {
          done[name] = { stand: measure(parts.filter(([n]) => n.startsWith('Stand')).flatMap(([, t]) => t)), walk: measure(parts.filter(([n]) => !n.startsWith('Stand')).flatMap(([, t]) => t)) };
        } else {
          const s = sim.summary(r), v = s.values;
          done[name] = { ...measure(parts.filter(([n]) => n !== 'Stop').flatMap(([, t]) => t)), load: s.joints.map(j => j.torque / j.fine * 100), watts: v['Average power, W'], cm: v['Distance walked, cm'], jolt: v['Knee jolt, N·m/s'], drift: v['IK drift, cm'], perMetre: v['Energy per metre, J'], turned: r.turned, watts0: 0 };
        }
      } catch (e) { done[name] = { error: String(e.stack) }; }
      left--;
    }
  };
  await Promise.all([work(), work()]);
}

/** The report's own list: tab `n` of `tabs` takes its share. */
export function report(n, tabs, only = '') {
  const jobs = [], widths = { 30: 'c73a01bba2', 32: 'ec6526df81', 34: 'a8e404b584', 36: '3221716494', 38: '1c4c281e06', 40: '505c599f0e', 42: 'a5808eb832' };
  const pivots = { 30: { '-6': '53b2f461ea', 0: 'd85865e4ef', 3: 'ed5b617d33', 6: '58d611e70a', 9: '3652e73085', 12: '3dccc43182', 15: '5f9817609e' }, 20: { 0: '54b7f6cd92', 9: 'a4fd86db9a' }, 10: { 0: '88ad303056', 12: 'e7688e19e0' } };
  for (const height of [2, 1, 0]) for (const [tilt, list] of Object.entries(pivots)) for (const [pivot, ref] of Object.entries(list)) {
    for (const [look, o] of [['up', { looky: 1 }], ['down', { looky: -1 }], ['diagonal', { looky: 0.7, lookx: 0.7 }]]) {
      if (look === 'up' || (tilt === '30' && '0,6,9,12'.split(',').includes(pivot) && height)) jobs.push([`tilt ${tilt} pivot ${pivot} height ${height} ${look}`, { route: 'looking', cycle: 0, ref, height, ...o }]);
    }
  }
  for (const height of [0, 1, 2, 3]) for (const cycle of [0, 1, 2]) for (const [width, ref] of Object.entries(widths)) {
    if (cycle === 0 || (width >= 32 && width <= 40)) jobs.push([`cycle ${cycle} height ${height} width ${width}`, { route: 'benchmark', cycle, ref, height }]);
  }
  run(jobs.filter((job, i) => i % tabs === n && job[0].includes(only)));
  return left;
}

/** One short line per finished test. */
export function lines() {
  const n = (v, d = 0) => v.toFixed(d), F = f => ['out of reach', 'overstretched', 'end of travel', 'carries nothing', 'on its belly', 'fewer than 3 feet'].map(k => n(f[k])).join('/') + ' slip ' + n(f.slip, 1);
  const M = m => `hip ${m.hip.map(v => n(v)).join(' ')} (${n(Math.max(...m.hip))}) knee ${n(Math.max(...m.knee))} fold ${n(Math.min(...m.fold))} max ${n(m.stretch)} spread ${n(m.spread)} foot ${F(m.foot)}`;
  return Object.entries(done).map(([k, v]) => v.error ? k + v.error : v.stand ? `${k} | ${M(v.stand)} | walk hip ${n(Math.max(...v.walk.hip))} knee ${n(Math.max(...v.walk.knee))} fold ${n(Math.min(...v.walk.fold))} foot ${F(v.walk.foot)}`
    : `${k} | load ${v.load.map(x => n(x)).join(' ')} jolt ${n(v.jolt)} W ${n(v.watts, 1)} J/m ${n(v.perMetre)} cm ${n(v.cm)} drift ${n(v.drift, 1)} turned ${n(v.turned)} fold ${n(Math.min(...v.fold))} max ${n(v.stretch)} foot ${F(v.foot)}`).sort().join('\n');
}

/** The second, finer list. */
export function finer(n, tabs) {
  const jobs = [], w = { 28: '71ea376790', 30: 'c73a01bba2', 32: 'ec6526df81', 34: 'a8e404b584', 36: '3221716494' };
  const p = { '30 pivot 12': '3dccc43182', '30 pivot 15': '5f9817609e', '30 pivot 18': '72709f52e1', '25 pivot 12': '517d6c510b', '25 pivot 15': 'f9945f52a9', '20 pivot 0': '54b7f6cd92', '20 pivot 12': '79d59380fd', '20 pivot 15': '5240d1723c', '20 pivot 18': '6e04653750', '15 pivot 12': '1f56a69434', '15 pivot 15': 'cd405dbab0' };
  for (const height of [1, 2, 0]) for (const [name, ref] of Object.entries(p)) for (const [look, o] of [['up', { looky: 1 }], ['down', { looky: -1 }], ['diagonal', { looky: 0.7, lookx: 0.7 }]]) {
    if (height || look === 'up') jobs.push([`tilt ${name} height ${height} ${look}`, { route: 'looking', cycle: 0, ref, height, ...o }]);
  }
  for (const height of [0, 1, 2, 3, 4]) for (const cycle of [0, 1, 2]) for (const [width, ref] of Object.entries(w)) {
    if (height === 4 || width < 30 || (width === '30' && cycle)) jobs.push([`cycle ${cycle} height ${height} width ${width}`, { route: 'benchmark', cycle, ref, height }]);
    if (height < 3 && width >= 30) jobs.push([`turning cycle ${cycle} height ${height} width ${width}`, { route: 'turning', cycle, ref, height }]);
  }
  run(jobs.filter((_, i) => i % tabs === n));
  return left;
}

/** The suggested settings together, against round 3 as it was (0). */
export function suggested(n, tabs) {
  const jobs = [];
  for (const [name, ref] of [['now', '11946f7763'], ['suggested', '7853fec68d'], ['down to 30', '5fee54abb2']]) for (const height of [0, 1, 2, 3]) {
    for (const cycle of [0, 1, 2]) for (const route of ['benchmark', 'turning']) if (route === 'benchmark' || height < 2) jobs.push([`${name} ${route} cycle ${cycle} height ${height}`, { route, cycle, ref, height }]);
    if (height < 3 && name !== 'down to 30') for (const [look, o] of [['up', { looky: 1 }], ['down', { looky: -1 }], ['side', { lookx: 1 }], ['diagonal', { looky: 0.7, lookx: 0.7 }]]) jobs.push([`${name} height ${height} look ${look}`, { route: 'looking', cycle: 0, ref, height, ...o }]);
  }
  run(jobs.filter((_, i) => i % tabs === n));
  return left;
}

/** Is a pivot 10 cm above the centre enough at 30 degrees? */
export function ten(n, tabs) {
  const jobs = [], looks = { up: { looky: 1 }, down: { looky: -1 }, side: { lookx: 1 }, diagonal: { looky: 0.7, lookx: 0.7 } };
  const add = (list, heights, which) => { for (const height of heights) for (const [name, ref] of Object.entries(list)) for (const look of which) jobs.push([`tilt ${name} height ${height} ${look}`, { route: 'looking', cycle: 0, ref, height, ...looks[look] }]); };
  const pivots = {'30 pivot 0':'05c6514052','30 pivot 8':'c9ba2bce97','30 pivot 10':'0fa6f485ef','30 pivot 12':'da77787bad',};
  add(pivots, [1, 2, 0], ['up', 'down', 'side', 'diagonal']);
  add({ '30 pivot 10': pivots['30 pivot 10'] }, [3, 4], ['up', 'down', 'diagonal']);
  add({'30 pivot 10 stance 28':'9bafda8ad2','30 pivot 10 stance 30':'5cf10efa74','30 pivot 10 stance 34':'81e9946148','30 pivot 10 stance 36':'1efe35e66c',}, [1, 2, 3], ['up', 'diagonal']);
  add({'28 pivot 10':'f6a274bb1a','26 pivot 10':'cee67d34e3','24 pivot 10':'8655bebb83','22 pivot 10':'f3db953008','20 pivot 10':'1bc8bed2fc','17 pivot 10':'081a883fe0','14 pivot 10':'63a092c8b2',}, [1, 2], ['up', 'diagonal']);
  run(jobs.filter((_, i) => i % tabs === n));
  return left;
}

/** How steady the body goes while it walks: speed changes (% of the mean speed) and swaying from side to side (degrees). */
function steadiness(parts) {
  const speed = [], sway = [];
  for (const [name, ticks] of parts) {
    if (/Stop|Stand/.test(name)) continue;
    const t = ticks.filter(f => f.ms > ticks[0].ms + 2000);
    if (t.length < 500) continue;
    const v = [], yaw = [], every = Math.max(1, Math.round(100 / (t[1].ms - t[0].ms)));
    for (let i = every; i < t.length; i += every) v.push(Math.hypot(t[i].pose.x - t[i - every].pose.x, t[i].pose.y - t[i - every].pose.y) / (t[i].ms - t[i - every].ms) * 1000);
    for (let i = 0; i < t.length; i += every) yaw.push(t[i].pose.yaw * 180 / Math.PI);
    const n = yaw.length, slope = (yaw.at(-1) - yaw[0]) / (n - 1), rest = yaw.map((y, i) => y - i * slope), m = mean(rest), mv = mean(v);
    sway.push(Math.sqrt(mean(rest.map(y => (y - m) ** 2))));
    if (mv > 3) speed.push(Math.sqrt(mean(v.map(x => (x - mv) ** 2))) / mv * 100);
  }
  return { speed: speed.length ? mean(speed) : 0, sway: mean(sway) };
}

/** Everything the comparison of versions needs of one run. */
export async function measureRun(options) {
  const r = sim.analyseRoute(await sim.fetchRoute(options)), s = sim.summary(r), v = s.values;
  const parts = r.sections.map((q, k) => [q.name, sim.part(r, k)]), walk = parts.filter(([n]) => !/Stop|Stand/.test(n)).flatMap(([, t]) => t), stand = parts.filter(([n]) => /Stand/.test(n)).flatMap(([, t]) => t);
  const steps = s.parts.filter(p => p.steps > 3), n = steps.reduce((a, p) => a + p.steps, 0) || 1;
  return {
    yaw: s.joints[0].torque / s.joints[0].fine * 100, lift: s.joints[1].torque / s.joints[1].fine * 100, knee: s.joints[2].torque / s.joints[2].fine * 100,
    hp: s.joints[1].pulses, kp: s.joints[2].pulses, W: v['Average power, W'], Jm: v['Energy per metre, J'], cm: v['Distance walked, cm'], jolt: v['Knee jolt, N·m/s'], liftJolt: v['Hip lift jolt, N·m/s'], drift: v['IK drift, cm'],
    turned: v['Turned, degrees'], step: steps.reduce((a, p) => a + p.steps * (p.firstSteps + p.lastSteps) / 2, 0) / n, ...steadiness(parts), foot: walk.length ? sim.footing(walk) : null, fold: walk.length ? measure(walk).fold : null,
    stand: stand.length ? measure(stand) : null, parts: s.parts,
  };
}

/** The comparison with the original: the steps from the original code to the suggested one, in 18 tests. */
export const LADDER = [['original', 'main'], ['round 1', 'ef428d6'], ['round 2', 'bc32629'], ['round 3', '11946f7763'], ['pivot', '0fa6f485ef'], ['all', 'f83bffea74']];
export const WHOLE = [0, 1, 2].flatMap(cycle => [0, 1, 2].map(height => [`${cycle} walk ${height}`, { route: 'benchmark', cycle, height }]).concat([[`${cycle} turn 2`, { route: 'turning', cycle, height: 2 }], [`${cycle} route 2`, { route: 'route', cycle, height: 2 }]]))
  .concat([['up 2', { route: 'looking', height: 2, looky: 1 }], ['diagonal 2', { route: 'looking', height: 2, looky: 0.7, lookx: 0.7 }], ['up 1', { route: 'looking', height: 1, looky: 1 }], ['up 0', { route: 'looking', height: 0, looky: 1 }], ['down 2', { route: 'looking', height: 2, looky: -1 }]]);
export async function measureAll(jobs) {
  window.done = {}; window.left = jobs.length;
  const work = async () => { for (let j; (j = jobs.shift());) { try { done[j[0]] = await measureRun(j[1]); } catch (e) { done[j[0]] = { error: String(e.stack) }; } left--; } };
  await Promise.all([work(), work()]);
}
export function whole(n, tabs) {
  measureAll(LADDER.flatMap(([name, ref]) => WHOLE.map(([test, o]) => [`${name}|${test}`, { cycle: 0, ref, ...o }])).filter((_, i) => i % tabs === n));
  return left;
}

/** Does filtering the direction stick add anything? */
export const STICK = [['today', '89f3a53b30'],['no limit', '32a1788bfb'],['limit 100', '64d6fa85ad'],['limit 60', 'd07fe588d3'],['limit 30', '087d68ee07'],['filter 0.05', '45b413999c'],['filter 0.1', 'fcd947e3c0'],['filter 0.2', 'fe42858e11'],['filter 0.4', '60faf5949e'],['jerk 4000', '978481f6ea'],['jerk 2000', '6e049a812c'],['jerk 1000', '26e340cc5a'],['jerk 400', 'c0c4cfecce'],['original', 'main'],['round 1', 'ef428d6']];
export function stick(n, tabs) {
  measureAll(STICK.flatMap(([name, ref]) => [0, 1, 2].map(cycle => [`${name}|${cycle}`, { route: 'stick', cycle, ref, height: 2 }])).filter((_, i) => i % tabs === n));
  return left;
}
export function brief() {
  const n = (v, d = 0) => v == null ? '-' : (+v).toFixed(d), F = f => f ? ['out of reach', 'end of travel', 'carries nothing', 'on its belly', 'fewer than 3 feet'].map(k => n(f[k])).join('/') + '/' + n(f.slip, 1) : '-';
  return Object.entries(done).map(([k, v]) => v.error ? k + ' ' + v.error.slice(0, 80) : [k, n(v.yaw), n(v.lift), n(v.knee), n(v.hp), n(v.kp), n(v.jolt), n(v.liftJolt), n(v.W, 1), n(v.Jm), n(v.cm), n(v.drift, 1), n(v.step, 1), n(v.speed), n(v.sway, 1), n(v.turned), F(v.foot)].join(' ') + (v.stand ? ` S ${n(Math.max(...v.stand.hip))} ${n(Math.max(...v.stand.knee))} ${n(Math.min(...v.stand.fold))} ${n(v.stand.spread)} ${F(v.stand.foot)}` : '')).sort().join('\n');
}
/** The stick test per kind of move: peak jolt and load, how long the body takes to follow, and how far it runs on. */
export function moves() {
  const n = (v, d = 0) => (+v).toFixed(d);
  return Object.entries(done).map(([k, v]) => v.error ? k + v.error : k + ' | ' + v.parts.filter(p => p.name !== 'Stand').map(p => [p.name.replace(/[a-z ]/g, ''), n(p.jolt), n(p.lift * 2), n(p.knee * 2), p.pulses, n(p.cm, 1), n(p.turn)].join(' ')).join(' | ')).sort().join('\n');
}
/** The long route for the dashboard's charts, per version and walk cycle, at 18.2 cm. */
export async function routes(versions) {
  const runs = [], jobs = versions.flatMap(([version, ref]) => [0, 1, 2].map(cycle => ({ version, ref, cycle }))); window.left = jobs.length;
  const work = async () => { for (let j; (j = jobs.shift());) { const r = sim.analyseRoute(await sim.fetchRoute({ route: 'route', cycle: j.cycle, ref: j.ref, height: 2 })); runs.push({ version: j.version, gait: j.cycle, test: 'route', ...sim.summary(r) }); left--; } };
  await Promise.all([work(), work()]);
  return (await fetch('/round', { method: 'POST', body: JSON.stringify({ id: 'tmp-runs', runs }) })).status;
}
/** Compare settings: `refs` is [[name, commit], ...], spread over the tabs. */
export function versus(refs, tests, n, tabs) {
  measureAll(refs.flatMap(([name, ref]) => WHOLE.filter(([t]) => tests.includes(t)).map(([t, o]) => [`${name}|${t}`, { cycle: 0, ref, ...o }])).filter((_, i) => i % tabs === n));
  return left;
}

/**
 * Step circle efficiency: the share of time the feet travel at useful speed through their step circle, on
 * the ground or in the air, instead of changing direction. Per foot, once the walk is steady:
 *   carry, swing  moving: on the ground at 70% or more of the speed the body asks there; in the air at half
 *                 or more of that foot's top swing speed
 *   lift, land    in the air but slow, in the first and second half of the step: this is where it turns round
 *   wait          on the ground, but the body has slowed down or stopped
 * `air` is the moving share of the time in the air only. `use` is how much of the circle a foot crosses on the
 * ground, along its own path: in a turn the inner feet have shorter paths, in proportion to their speed.
 */
export function circle(ticks, radius) {
  const t = ticks.filter(f => f.ms > ticks[0].ms + 1500), every = Math.max(1, Math.round(16 / (t[1].ms - t[0].ms))), s = t.filter((_, i) => i % every === 0);
  const secs = (s.at(-1).ms - s[0].ms) / 1000, turn = (s.at(-1).pose.yaw - s[0].pose.yaw) / secs;
  let vx = 0, vy = 0; // mean speed in the body frame
  for (let i = 1; i < s.length; i++) { const a = s[i - 1].pose, dx = s[i].pose.x - a.x, dy = s[i].pose.y - a.y, c = Math.cos(a.yaw), n = Math.sin(a.yaw); vx += (c * dx + n * dy) / secs; vy += (c * dy - n * dx) / secs; }
  const centre = LEGS.map(i => s[0].feet[i].c), flow = LEGS.map(i => [-(vx - turn * centre[i][1]), -(vy + turn * centre[i][0])]), pace = flow.map(v => Math.hypot(...v)), fastest = Math.max(...pace);
  const sum = { carry: 0, swing: 0, lift: 0, land: 0, wait: 0 }, lengths = []; let steps = 0;
  for (const i of LEGS) {
    if (pace[i] < 0.15 * fastest) continue; // a foot near the turning point hardly moves
    const u = flow[i].map(v => v / pace[i]), v = s.map((f, k) => { const g = s[Math.max(0, k - 1)], h = s[Math.min(s.length - 1, k + 1)], dt = (h.ms - g.ms) / 1000; return [0, 1].map(x => (h.tips[i][x] - g.tips[i][x]) / dt); });
    const along = v.map(w => w[0] * u[0] + w[1] * u[1]);
    for (let k = 0, end; k < s.length; k = end) {
      for (end = k + 1; end < s.length && s[end].down[i] === s[k].down[i]; end++);
      if (k === 0 || end === s.length) continue; // cut off by the edge of the test
      if (s[k].down[i]) {
        let way = 0;
        for (let n = k; n < end; n++) { along[n] >= 0.7 * pace[i] ? sum.carry++ : sum.wait++; way += along[n] * every * (t[1].ms - t[0].ms) / 1000; }
        if (end - k > 3) lengths.push(way / (2 * radius * pace[i] / fastest));
      } else {
        const speed = v.slice(k, end).map(w => Math.hypot(...w)), top = Math.max(...speed); steps++;
        for (let n = k; n < end; n++) along[n] < 0 && -along[n] >= 0.5 * top ? sum.swing++ : n < (k + end) / 2 ? sum.lift++ : sum.land++;
      }
    }
  }
  const all = Object.values(sum).reduce((a, b) => a + b, 0) || 1, out = Object.fromEntries(Object.entries(sum).map(([k, v]) => [k, v / all * 100]));
  return { moving: out.carry + out.swing, ...out, air: out.swing / (out.swing + out.lift + out.land || 1) * 100, use: mean(lengths.length ? lengths : [0]) * 100, pace: fastest, secs, steps };
}
/** The efficiency of every steady part of a run: straight walks from the benchmark, turns and curves from the turning test. */
export async function circles(options) {
  const text = await sim.fetchRoute(options), radius = +/"stepRadius":([\d.]+)/.exec(text)[1], r = sim.analyseRoute(text);
  return { radius, parts: r.sections.map((q, k) => [q.name, sim.part(r, k)]).filter(([n]) => !/Stop|Stand/.test(n)).map(([name, ticks]) => ({ name, ...circle(ticks, radius) })) };
}
export async function allCircles(refs, n, tabs, cycles = [0, 1, 2]) {
  const jobs = refs.flatMap(([name, ref]) => cycles.flatMap(cycle => ['benchmark', 'turning'].map(route => [`${name}|${cycle} ${route}`, { route, cycle, ref, height: 2 }]))).filter((_, i) => i % tabs === n);
  window.rings = {}; window.left = jobs.length;
  for (const [name, o] of jobs) { try { rings[name] = await circles(o); } catch (e) { rings[name] = { error: String(e.stack) }; } left--; }
}

/**
 * What the steady torque of a knee leaves out. Guesses: friction 0.7, a foot that hits the floor with 0.25 kg
 * of lower leg behind it, and a stiffness of 30 N/mm. Compare versions with these numbers, not with a limit.
 *   impact  N·m in the knee when a foot lands: speed x sqrt(stiffness x mass) x distance from knee to foot
 *   scrub   N·m that bends the knee when a foot is dragged over the floor along the leg
 *   side    N·m across the knee when it is dragged sideways: the gears and the horn take this, not the motor
 *   total   steady + impact + scrub, joint side; flips: times per second the load changes sign, through the backlash
 */
export function shocks(ticks) {
  const IMPACT = Math.sqrt(30000 * 0.25), out = { steady: [], impact: [], scrub: [], side: [], total: [], land: [] }; let flips = 0;
  const sign = LEGS.map(() => 0);
  const back = Math.max(1, Math.round(12 / (ticks[1].ms - ticks[0].ms))); // look 12 ms back, whatever the time step
  for (let k = 1; k < ticks.length; k++) {
    const f = ticks[k], g = ticks[Math.max(0, k - back)], dt = (f.ms - g.ms) / 1000, down = LEGS.filter(i => f.down[i] && g.down[i]);
    // How the ground moves under the body, from the body's own travel; what a foot does more than that is sliding
    const turn = (f.pose.yaw - g.pose.yaw), dx = f.pose.x - g.pose.x, dy = f.pose.y - g.pose.y, c = Math.cos(g.pose.yaw), n = Math.sin(g.pose.yaw), mx = c * dx + n * dy, my = c * dy - n * dx;
    let worst = { steady: 0, impact: 0, scrub: 0, side: 0, total: 0, land: 0 };
    for (const i of LEGS) {
      const [, , knee, foot] = f.legs[i], [hip] = f.legs[i], steady = Math.abs(f.torque[i][2]), arm = Math.hypot(foot[0] - knee[0], foot[1] - knee[1]) / 100, drop = Math.abs(knee[2] - foot[2]) / 100;
      const land = f.landing[i] / 100, impact = land * IMPACT * arm; let scrub = 0, side = 0;
      if (down.includes(i) && dt > 0) {
        const p = g.tips[i], sx = (f.tips[i][0] - (p[0] + turn * p[1] - mx)) / dt, sy = (f.tips[i][1] - (p[1] - turn * p[0] - my)) / dt, s = Math.hypot(sx, sy) || 1;
        const force = 0.7 * f.push[i] * Math.min(1, s / 4), a = Math.atan2(foot[1] - hip[1], foot[0] - hip[0]), out1 = (sx * Math.cos(a) + sy * Math.sin(a)) / s, across = (-sx * Math.sin(a) + sy * Math.cos(a)) / s;
        scrub = force * Math.abs(out1) * drop; side = force * Math.abs(across) * drop;
      }
      const now = Math.abs(f.torque[i][2]) > 0.05 ? Math.sign(f.torque[i][2]) : 0; if (now && sign[i] && now !== sign[i]) flips++; if (now) sign[i] = now;
      const all = { steady, impact, scrub, side, land: land * 100, total: steady + impact + scrub }; for (const q in worst) worst[q] = Math.max(worst[q], all[q]);
    }
    for (const q in worst) out[q].push(worst[q]);
  }
  const at = (l, p) => [...l].sort((a, b) => a - b)[Math.floor((l.length - 1) * p)], hits = out.impact.filter(v => v > 0);
  return { steady: at(out.steady, 0.99), impact: at(hits.length ? hits : [0], 0.9), scrub: at(out.scrub, 0.99), side: at(out.side, 0.99), total: at(out.total, 0.995), land: at(out.land.filter(v => v > 0).length ? out.land.filter(v => v > 0) : [0], 0.9), bend: mean(ticks.map(f => mean(f.bend))), bendTop: at(ticks.map(f => Math.max(...f.bend)), 0.99), stops: ticks.filter((f, k) => k && LEGS.some(i => f.bend[i] >= 5 && ticks[k - 1].bend[i] < 5)).length, flips: flips / ((ticks.at(-1).ms - ticks[0].ms) / 1000) };
}
export function setHip(give, damping) { for (const [id, v] of [['hipForce', give], ['damping', damping]]) { const e = document.getElementById(id); e.value = v; e.dispatchEvent(new Event('change')); } }
/** Knee shocks for each version, and the same walk with a softer hip. */
export async function allShocks(refs, softness, n, tabs, tests = [['benchmark', 2], ['turning', 2], ['route', 2]]) {
  const jobs = refs.flatMap(([name, ref]) => [0, 1, 2].flatMap(cycle => tests.map(([route, height]) => [`${name}|${cycle} ${route}`, { route, cycle, ref, height }]))).filter((_, i) => i % tabs === n);
  window.hits = {}; window.left = jobs.length;
  for (const [name, o] of jobs) {
    const text = await sim.fetchRoute(o);
    for (const [give, damping] of softness) {
      setHip(give, damping); const r = sim.analyseRoute(text), s = sim.summary(r), ticks = r.sections.flatMap((q, k) => sim.part(r, k));
      hits[`${name}|${give} kg ${damping} ms`] = { ...shocks(ticks), hip: s.joints[1].torque / s.joints[1].fine * 100, knee: s.joints[2].torque / s.joints[2].fine * 100, jolt: s.values['Knee jolt, N·m/s'], hipJolt: s.values['Hip lift jolt, N·m/s'], cm: s.values['Distance walked, cm'] };
    }
    left--;
  }
  setHip(5, 30);
}
export const table = o => Object.entries(o).map(([k, v]) => k + ' ' + (v.parts ? v.parts.map(p => `\n   ${p.name}: moving ${p.moving.toFixed(0)} (carry ${p.carry.toFixed(0)} swing ${p.swing.toFixed(0)} lift ${p.lift.toFixed(0)} land ${p.land.toFixed(0)} wait ${p.wait.toFixed(0)}) air ${p.air.toFixed(0)} use ${p.use.toFixed(0)} pace ${p.pace.toFixed(1)}`).join('') : Object.entries(v).map(([a, b]) => a + ' ' + (typeof b === 'number' ? b.toFixed(b < 10 ? 2 : 0) : b)).join(' '))).sort().join('\n');

/** Any list of runs [name, options], shared between `tabs` tabs, two values deep: loads, footing and how far the suspension bends. */
export async function footRuns(list, n, tabs) {
  const jobs = list.filter((_, i) => i % tabs === n); window.feet = {}; window.left = jobs.length;
  for (const [name, o] of jobs) {
    try {
      const m = await measureRun(o), r = sim.analyseRoute(await sim.fetchRoute(o)), all = r.sections.flatMap((s, k) => /Stop/.test(s.name) ? [] : sim.part(r, k)), still = r.sections.flatMap((s, k) => /Stand/.test(s.name) ? sim.part(r, k).slice(-300) : []);
      const F = f => f && ['out of reach', 'overstretched', 'end of travel', 'carries nothing', 'on its belly', 'fewer than 3 feet'].map(k => f[k].toFixed(0)).join('/') + ' slip ' + f.slip.toFixed(1);
      feet[name] = { hip: m.lift, knee: m.knee, cm: m.cm, W: m.W, standHip: m.stand ? Math.max(...m.stand.hip) : '-', standKnee: m.stand ? Math.max(...m.stand.knee) : '-', loaded: m.stand ? m.stand.push.filter(p => p > 1).length : '-', standFoot: F(m.stand?.foot) ?? '-', walkFoot: F(m.foot) ?? '-', bend: mean(all.map(f => mean(f.bend))), bendTop: top(all.map(f => Math.max(...f.bend))), stillBend: still.length ? Math.max(...LEGS.map(l => mean(still.map(f => f.bend[l])))) : '-' };
    } catch (e) { feet[name] = { error: String(e.stack) }; }
    left--;
  }
}
export function footList() {
  const list = [], looks = { up: { looky: 1 }, diagonal: { looky: 0.7, lookx: 0.7 } };
  for (const height of [2, 1, 0]) for (const [name, ref] of [['original', 'main'], ['new, pivot in the centre', '05c6514052'], ['new, pivot 10', '0ffa159']]) for (const [look, o] of Object.entries(looks)) list.push([`tilt height ${height} ${look} | ${name}`, { route: 'looking', cycle: 0, ref, height, ...o }]);
  for (const height of [0, 1]) for (const cycle of [0, 1, 2]) for (const [name, ref] of [['stance 32', '0fa6f485ef'], ['stance 36 to 32', '0ffa159'], ['original', 'main']]) list.push([`walk height ${height} cycle ${cycle} | ${name}`, { route: 'benchmark', cycle, ref, height }]);
  for (const cycle of [0, 1, 2]) for (const [name, ref] of [['original', 'main'], ['calm', '0ffa159'], ['quicker', 'b8ff06599c'], ['longer', '860ead67c5']]) for (const route of ['benchmark', 'turning']) list.push([`${route} cycle ${cycle} | ${name}`, { route, cycle, ref, height: 2 }]);
  return list;
}

/** One line of numbers for every run [name, options]: speed, knee shocks, step circles, footing and collisions. */
export async function sweep(list, n, tabs) {
  const jobs = list.filter((_, i) => i % tabs === n); window.swept = {}; window.left = jobs.length;
  for (const [name, o] of jobs) {
    try {
      const text = await sim.fetchRoute(o), radius = +/"stepRadius":([\d.]+)/.exec(text)[1], r = sim.analyseRoute(text), s = sim.summary(r), parts = r.sections.map((q, k) => [q.name, sim.part(r, k)]).filter(([q]) => !/Stop/.test(q)), ticks = parts.flatMap(([, t]) => t);
      const walks = parts.filter(([q]) => !/Stand/.test(q)), rings = walks.filter(([, t]) => t.at(-1).ms - t[0].ms > 4000).map(([, t]) => circle(t, radius)), k = shocks(ticks), f = sim.footing(ticks), avg = key => rings.length ? mean(rings.map(q => q[key])) : 0, met = {};
      for (const t of ticks) for (const [a, m, b, q] of t.touches) { const key = `${m} + ${b < 0 ? 'body' : q}`; met[key] = (met[key] ?? 0) + 1; }
      swept[name] = { cm: s.values['Distance walked, cm'], turned: r.turned, W: s.values['Average power, W'], knee: s.joints[2].torque / s.joints[2].fine * 100, hip: s.joints[1].torque / s.joints[1].fine * 100, total: k.total, impact: k.impact, side: k.side, moving: avg('moving'), use: avg('use'), pace: avg('pace'), gap: f.gap, touch: f['legs touch'], met: Object.entries(met).map(([a, b]) => a + ' ' + (b / ticks.length * 100).toFixed(1) + '%').join('; ') || '-',
        foot: ['out of reach', 'overstretched', 'end of travel', 'carries nothing', 'on its belly', 'fewer than 3 feet'].map(q => f[q].toFixed(0)).join('/'), slip: f.slip, drift: s.values['IK drift, cm'], jolt: s.values['Knee jolt, N·m/s'] };
    } catch (e) { swept[name] = { error: String(e.stack) }; }
    left--;
  }
}

/** The same run worked out with ever smaller time steps: do the peaks settle? */
export async function steps(options, fines = [4, 8, 16]) {
  const text = await sim.fetchRoute(options), out = {};
  for (const n of fines) {
    const t0 = performance.now(), r = sim.analyseRoute(text, n), ms = performance.now() - t0, s = sim.summary(r), t = r.sections.flatMap((q, k) => sim.part(r, k)), k = shocks(t), f = sim.footing(t);
    out[`${8 / n} ms`] = { cm: s.values['Distance walked, cm'], slip: f.slip, knee: s.joints[2].torque / s.joints[2].fine * 100, hip: s.joints[1].torque / s.joints[1].fine * 100, total: k.total, impact: k.impact, land: k.land, scrub: k.scrub, jolt: s.values['Knee jolt, N·m/s'], W: s.values['Average power, W'], drift: s.values['IK drift, cm'], gap: f.gap, usPerStep: ms * 1000 / r.frames.length };
  }
  return out;
}

/**
 * How one walk goes, part by part: which leg lifts when, how even the body moves, and how safely it stands.
 * `lifts`: [seconds, leg], legs 0 to 5 counted round the body. `speed` is the average (cm/s) and `uneven` how
 * much it varies in % (over 0.2 s, without the start: 2 s, or 8 s in a long walk). `air`: share of the time each number of feet is up.
 * `margin`: how far (cm) the weight stays inside the supporting feet, the lowest and the 5% lowest.
 * `apart`: how often the next leg to lift is a neighbour, one further, or opposite.
 */
export async function story(options) {
  const r = sim.analyseRoute(await sim.fetchRoute(options), 4), out = [];
  r.sections.forEach((s, k) => {
    const all = sim.part(r, k); if (all.at(-1).ms - all[0].ms < 5000) return;
    const t0 = all[0].ms, lifts = [], lands = [], skip = all.at(-1).ms - t0 > 15000 ? 8 : 2, ticks = all.filter(f => f.ms > t0 + skip * 1000), up = Array(7).fill(0), margin = [];
    all.forEach((f, n) => { if (n) for (let i = 0; i < 6; i++) { if (f.feet[i].up && !all[n - 1].feet[i].up) lifts.push([(f.ms - t0) / 1000, i]); if (!f.down[i] && all[n - 1].down[i]) lands.push(i); } });
    for (const f of ticks) {
      up[f.feet.filter(q => q.up).length]++;
      const c = [f.body[0], f.body[1]], pts = f.tips.filter((_, i) => f.down[i]).map(p => [p[0] - c[0], p[1] - c[1]]).sort((a, b) => Math.atan2(a[1], a[0]) - Math.atan2(b[1], b[0]));
      let m = 99; pts.forEach((p, i) => { const q = pts[(i + 1) % pts.length]; m = Math.min(m, (p[0] * q[1] - p[1] * q[0]) / Math.hypot(q[0] - p[0], q[1] - p[1])); }); margin.push(m);
    }
    const w = 100, v = []; for (let n = w; n < ticks.length; n += 10) v.push([Math.hypot(ticks[n].pose.x - ticks[n - w].pose.x, ticks[n].pose.y - ticks[n - w].pose.y), ticks[n].ms - ticks[n - w].ms, Math.abs(ticks[n].pose.yaw - ticks[n - w].pose.yaw) * 57.3].map((x, i, a) => i === 1 ? x : x / a[1] * 1000));
    const mean = v.reduce((a, b) => a + b[0], 0) / v.length, sd = Math.sqrt(v.reduce((a, b) => a + (b[0] - mean) ** 2, 0) / v.length); margin.sort((a, b) => a - b);
    const late = lifts.filter(l => l[0] > skip), gaps = late.slice(1).map((l, i) => l[0] - late[i][0]), jump = [0, 0, 0, 0]; late.slice(1).forEach((l, i) => { const d = Math.abs(l[1] - late[i][1]); jump[Math.min(d, 6 - d)]++; });
    out.push({ name: s.name, order: late.map(l => l[1]).join(''), speed: mean.toFixed(1), slowest: Math.min(...v.map(x => x[0])).toFixed(1), uneven: (sd / mean * 100).toFixed(0), turn: (v.reduce((a, b) => a + b[2], 0) / v.length).toFixed(0), gap: `${Math.min(...gaps).toFixed(2)}-${Math.max(...gaps).toFixed(2)} s`, air: up.map(x => (x / ticks.length * 100).toFixed(0)).join('/'), margin: `${margin[0].toFixed(1)} / ${margin[Math.floor(margin.length / 20)].toFixed(1)}`, apart: jump.join('/') });
  });
  return out;
}
export const tell = list => list.map(o => Object.entries(o).map(([k, v]) => k === 'name' ? v + ':' : `${k} ${v}`).join(' ')).join('\n');

const SIDE = ['right', 'front right', 'front left', 'left', 'back left', 'back right'];
/**
 * Every collision in one run, with what was going on: which parts, when and for how long, the part of the
 * test, how far the body was tilted and moving, and whether each foot was up. `near` is the nearest miss, also described.
 */
export function clashes(r) {
  const found = []; let open = null, near = null;
  const tell = (f, k) => ({ part: r.sections[k].name, at: ((f.ms - r.sections[k].ms) / 1000).toFixed(2), gap: +f.gap.toFixed(2), tilt: +f.body[5].toFixed(0), height: +f.body[2].toFixed(1), speed: +f.speed.toFixed(0), up: f.feet.map((q, i) => q.up ? SIDE[i] : '').filter(Boolean).join(', ') || 'no feet' });
  r.sections.forEach((s, k) => { for (const f of sim.part(r, k)) {
    if (!near || f.gap < near.gap) near = tell(f, k);
    if (f.touches.length) {
      const [a, m, b, n] = f.touches[0], who = `${SIDE[a]} ${m} + ${b < 0 ? 'body' : SIDE[b] + ' ' + n}`;
      if (open && open.who === who && f.ms - open.last < 200) { open.last = f.ms; open.ms = Math.round(f.ms - open.from); open.deepest = Math.min(open.deepest, +f.gap.toFixed(2)); }
      else found.push(open = { who, ...tell(f, k), from: f.ms, last: f.ms, ms: 0, deepest: +f.gap.toFixed(2) });
    }
  } });
  return { near, found };
}
/** The standard check of a version: scores, footing and collisions for `list` of [name, options], this tab's share. */
export async function check(list, n = 0, tabs = 1, fine = 4) {
  window.checked = {}; window.left = 0; const mine = list.filter((_, i) => i % tabs === n); window.left = mine.length;
  for (const [name, options] of mine) {
    try {
      const r = sim.analyseRoute(await sim.fetchRoute(options), fine), s = sim.summary(r), t = r.sections.flatMap((q, k) => sim.part(r, k)), k = shocks(t), f = sim.footing(t), c = clashes(r);
      checked[name] = { cm: +s.values['Distance walked, cm'].toFixed(0), W: +s.values['Average power, W'].toFixed(0), knee: +(s.joints[2].torque / s.joints[2].fine * 100).toFixed(0), hip: +(s.joints[1].torque / s.joints[1].fine * 100).toFixed(0), total: +k.total.toFixed(1), hit: +k.impact.toFixed(1), slip: +f.slip.toFixed(1), bad: FAULT.map(q => +f[q].toFixed(1)).join('/'), gap: c.near.gap, near: c.near, found: c.found };
    } catch (e) { checked[name] = { error: e.message }; }
    window.left--;
  }
}
const FAULT = ['out of reach', 'overstretched', 'end of travel', 'carries nothing', 'on its belly', 'fewer than 3 feet'];

/** Stress per joint type in one run: highest and near-highest (99%) torque at the joint in N·m, as % of the servo's limit, hits and jerk. */
export function stress(r) {
  const ratio = r.model.legs[0].ratio;
  const t = r.sections.flatMap((s, k) => sim.part(r, k)), c = sim.config().settings, k = shocks(t), at = (l, p) => l.sort((a, b) => a - b)[Math.floor((l.length - 1) * p)], out = {};
  ['horizontal hip', 'vertical hip', 'knee'].forEach((name, j) => {
    const most = pick => t.map(f => Math.max(...pick(f).map(row => Math.abs(row[j])))), tq = most(f => f.torque), sv = most(f => f.servoTorque), lim = c.fine[j] * c.stall[j];
    out[name] = { top: +Math.max(...[at(tq, 1)]).toFixed(1), high: +at(tq, 0.99).toFixed(1), topPct: +(at(sv, 1) / lim * 100).toFixed(0), highPct: +(at(sv, 0.99) / lim * 100).toFixed(0), lag: +at(t.map(f => Math.max(...f.goal.map((g, i) => Math.abs((g[j] - f.servo[i][j]) / ratio[j])))), 0.99).toFixed(1), lagTop: +Math.max(...t.map(f => Math.max(...f.goal.map((g, i) => Math.abs((g[j] - f.servo[i][j]) / ratio[j]))))).toFixed(1), jolt: +at(most(f => f.jolt), 0.99).toFixed(0), jerk: +(at(most(f => f.jerk), 0.99) / 1000).toFixed(0), over: +(t.filter(f => f.servoTorque.some(row => row[j] > lim)).length / t.length * 100).toFixed(1) };
  });
  return { ...out, drift: +at(t.map(f => Math.max(...f.drift)), 0.99).toFixed(1), slip: +sim.footing(t).slip.toFixed(1), hitP90: +k.impact.toFixed(1), hitTop: +Math.max(...t.map(f => Math.max(...f.hit))).toFixed(1), total: +k.total.toFixed(1), scrub: +k.scrub.toFixed(1), parts: r.sections.map((q, k) => { const l = sim.part(r, k); let cm = 0; l.forEach((f, i) => { if (i) cm += Math.hypot(f.pose.x - l[i - 1].pose.x, f.pose.y - l[i - 1].pose.y); }); return `${q.name} ${(cm / (l.at(-1).ms - l[0].ms) * 1000).toFixed(1)}`; }).filter(q => !/top|Stand/.test(q)).join('; '), cm: +r.peaks.cm.toFixed(0), W: +(r.peaks.joules / r.peaks.secs).toFixed(0), secs: +r.peaks.secs.toFixed(0), clash: clashes(r).found.map(q => q.who + ' ' + q.part + ' ' + q.at + 's') };
}

/** Loads against walking speed: for each long part of a run, the speed over the ground and what the joints and the feet go through. */
export function pace(r) {
  const c = sim.config().settings, at = (l, p) => [...l].sort((a, b) => a - b)[Math.floor((l.length - 1) * p)], ratio = r.model.legs[0].ratio;
  return r.sections.map((s, k) => {
    let t = sim.part(r, k); if (/Stop|Stand/.test(s.name) || t.at(-1).ms - t[0].ms < 4000) return null;
    t = t.filter(f => f.ms > t[0].ms + 2000); const q = shocks(t), secs = (t.at(-1).ms - t[0].ms) / 1000, back = 20;
    let cm = 0; for (let i = 200; i < t.length; i += 200) cm += Math.hypot(t[i].pose.x - t[i - 200].pose.x, t[i].pose.y - t[i - 200].pose.y);
    const pct = j => +(at(t.map(f => Math.max(...f.servoTorque.map(row => row[j]))), 0.99) / c.fine[j] / c.stall[j] * 100).toFixed(0);
    const rate = j => +(at(t.map(f => Math.max(...f.rate.map(row => Math.abs(row[j] * ratio[j])))), 0.99) / sim.config().speeds[j] * 100).toFixed(0);
    return { name: s.name, v: +(cm / secs).toFixed(1), turn: +((t.at(-1).pose.yaw - t[0].pose.yaw) * 57.3 / secs).toFixed(0), knee: pct(2), hipV: pct(1), hipH: pct(0), hit: +q.impact.toFixed(1), hitTop: +Math.max(...t.map(f => Math.max(...f.hit))).toFixed(1), total: +q.total.toFixed(1), W: +mean(t.map(f => f.power)).toFixed(0), slip: +sim.footing(t).slip.toFixed(0), drift: +at(t.map(f => Math.max(...f.drift)), 0.99).toFixed(1), servo: [0, 1, 2].map(rate).join('/'), touch: +sim.footing(t)['legs touch'].toFixed(1), gap: +Math.min(...t.map(f => f.gap)).toFixed(1) };
  }).filter(Boolean);
}
export const rows = l => l.map(o => Object.entries(o).map(([k, v]) => k === 'name' ? v + ':' : `${k} ${v}`).join(' ')).join('\n');

/**
 * How evenly the body moves once a walk has settled. From the text of a run, so from what the robot code asks for:
 * the speed of the body over the feet that stand, in every control tick. For each long part: average, slowest and
 * fastest (cm/s or, turning on the spot, cm/s at the feet), `dip` = how far the slowest 2% lies below the average in %,
 * the highest acceleration (cm/s²) and jerk (m/s³) of the body, and `cycle`: speed and feet in the air every 40 ms.
 */
export function flow(text, from = 6000, span = 1600) {
  const lines = text.trim().split('\n').map(l => JSON.parse(l)), route = lines.find(l => l.t === 'route'), ticks = lines.filter(l => l.t === 'tick');
  return route.sections.map((s, k) => {
    const end = route.sections[k + 1]?.ms ?? route.end; if (/Stop|Stand/.test(s.name) || end - s.ms < 4000) return null;
    const t = ticks.filter(f => f.ms >= s.ms + Math.min(from, (end - s.ms) / 3) && f.ms < end), v = [];
    for (let i = 1; i < t.length; i++) {
      const dt = (t[i].ms - t[i - 1].ms) / 1000; let sum = [0, 0], n = 0, far = 0;
      t[i].feet.forEach((q, j) => { const p = t[i - 1].feet[j]; if (q.up || p.up || q.p[2] > 0.01 || p.p[2] > 0.01) return; const x = (p.p[0] - q.p[0]) / dt, y = (p.p[1] - q.p[1]) / dt; sum[0] += x; sum[1] += y; n++; far += Math.hypot(x, y); });
      v.push(n ? [Math.hypot(...sum) / n, far / n, dt, t[i].feet.filter(q => q.p[2] > 0.01).length, sum[0] / n, sum[1] / n] : [...(v.at(-1) ?? [0, 0, dt, 6, 0, 0])]);
    }
    const spot = v.reduce((a, q) => a + q[0], 0) < 0.3 * v.reduce((a, q) => a + q[1], 0), use = v.map(q => spot ? q[1] : q[0]);
    const w = 3, soft = use.map((_, i) => { const l = use.slice(Math.max(0, i - w), i + w + 1); return l.reduce((a, b) => a + b, 0) / l.length; }), at = (l, p) => [...l].sort((a, b) => a - b)[Math.floor((l.length - 1) * p)];
    const m = soft.reduce((a, b) => a + b, 0) / soft.length, acc = soft.slice(1).map((q, i) => (q - soft[i]) / v[i + 1][2]), jerk = acc.slice(3).map((q, i) => (q - acc[i]) / 3 / v[i + 3][2] / 100), start = Math.floor(v.length / 3), cycle = [];
    for (let i = start; i < start + span / 8; i += 5) cycle.push(`${soft[i]?.toFixed(0)}${'^'.repeat(v[i]?.[3] ?? 0)}`);
    return { name: s.name, mean: +m.toFixed(1), low: +at(soft, 0.02).toFixed(1), high: +at(soft, 0.98).toFixed(1), dip: +((1 - at(soft, 0.02) / m) * 100).toFixed(0), sd: +(Math.sqrt(soft.reduce((a, q) => a + (q - m) ** 2, 0) / soft.length) / m * 100).toFixed(0), acc: +at(acc.map(Math.abs), 0.99).toFixed(0), jerk: +at(jerk.map(Math.abs), 0.99).toFixed(0), cycle: cycle.join(' ') };
  }).filter(Boolean);
}

/** The same for the simulated body: how fast it really goes over the ground, with servo lag, suspension and slip. Averaged over 40 ms. */
export function glide(r, span = 1600) {
  return r.sections.map((s, k) => {
    let t = sim.part(r, k); if (/Stop|Stand/.test(s.name) || t.at(-1).ms - t[0].ms < 4000) return null;
    const t0 = t[0].ms, len = t.at(-1).ms - t0; t = t.filter(f => f.ms > t0 + Math.min(6000, len / 3));
    const per = Math.round(40 / (t[1].ms - t[0].ms)), hop = Math.round(per / 5), v = [], up = [];
    for (let i = per; i < t.length; i += hop) { const a = t[i - per], b = t[i]; v.push(Math.hypot(b.pose.x - a.pose.x, b.pose.y - a.pose.y) / 0.04 || 0); up.push(6 - b.down.filter(Boolean).length); }
    const spot = v.reduce((a, b) => a + b, 0) / v.length < 1.5; if (spot) for (let i = per, n = 0; i < t.length; i += hop, n++) v[n] = Math.abs(t[i].pose.yaw - t[i - per].pose.yaw) * 57.3 / 0.04;
    const m = v.reduce((a, b) => a + b, 0) / v.length, at = (l, p) => [...l].sort((a, b) => a - b)[Math.floor((l.length - 1) * p)], z = t.map(f => f.rest[0] + f.body[2]), start = Math.floor(v.length / 3), cycle = [];
    for (let i = start; i < start + span / 8; i += 5) cycle.push(`${v[i]?.toFixed(0)}${'^'.repeat(up[i] ?? 0)}`);
    return { name: s.name, unit: spot ? 'deg/s' : 'cm/s', mean: +m.toFixed(1), low: +at(v, 0.02).toFixed(1), high: +at(v, 0.98).toFixed(1), dip: +((1 - at(v, 0.02) / m) * 100).toFixed(0), sd: +(Math.sqrt(v.reduce((a, q) => a + (q - m) ** 2, 0) / v.length) / m * 100).toFixed(0), bob: +(at(z, 0.98) - at(z, 0.02)).toFixed(2), cycle: cycle.join(' ') };
  }).filter(Boolean);
}
