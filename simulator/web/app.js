// The simulator page. In order:
//   1. settings and the simulated ground
//   2. what happens for each control tick (servo speed limit, drift, standing, travel)
//   3. messages from the robot program, commands back to it
//   4. gamepad: keyboard, mouse sticks, buttons, and a real pad
//   5. time controls
//   6. face screen
//   7. 3D view
//   8. numbers and charts
//   9. test route
// The maths is in kinematics.js (skeleton, standing, travel) and load.js (torque, jolt, power).
import * as THREE from 'three';
import { OrbitControls } from './vendor/OrbitControls.js';
import { footCentre, BONE, KNEE, FOOT, servoDeg, hasBump, BUMP, jointRange, legPoints } from './kinematics.js';
import { G, KGCM, RAD, WINDOW } from './load.js';
import { state, BUMPS, FINE, HIP_BEND, FAULTS, newPeaks, prepareModel, footing, kneeBend, analyse as work, analyseStep as workStep, stepper } from './physics.js';
import { buildHead, paintFace, smallFace } from './head.js';
import { FACE_STRAIGHT } from './calibration.js';

const $ = id => document.getElementById(id);

// ================ 1. settings and ground ================
const LEG_NAMES = ['Right', 'Front right', 'Front left', 'Left', 'Back left', 'Back right'];
const LEG_COLORS = ['#ff8a65', '#ffd166', '#8fd694', '#5ec8d8', '#8ea6ff', '#e08fd0'];
const JOINTS = ['hip yaw', 'hip lift', 'knee'];
const KEEP = 3750;        // control ticks to remember: 30 s of 8 ms ticks

let flatFloor = false; // the test route runs without bumps
let fieldFloor = false; // the benchmark runs over a field of small ones, see bumpField()
/** Servo speeds in degrees per second at the servo shaft, in the order of JOINTS. */
function servoSpeeds() {
  if (!$('limitOn').checked) return [1e9, 1e9, 1e9];
  const speed = id => 60 / Math.max(0.02, Number($(id).value) || 0.16); // datasheets quote seconds per 60 degrees
  return [speed('speed270'), speed('speed180'), speed('speed270')];
}

// --- The suspension of the vertical hip: a spring in the thigh, the same up and down, with a stop at 5 degrees.
// `force` is the force on the knee (kg) that bends it all the way: an estimate from the robot's owner. The robot code does not know
// about it, so the body sinks a little and a lifted foot must first rise that far before it is off the floor.
const THIGH = 0.15, REACH = 0.12; // degrees; metres from hip to knee; and from hip to foot, seen from above
/** Torque in the hip (N·m) at which the spring reaches its stop. */
const hipStop = force => force ? force * G * THIGH : Infinity;
/** How far (cm) a foot gives through the hip spring under a weight in kg. */
const hipGive = (force, weight) => force ? weight * G * REACH ** 2 / (hipStop(force) / (HIP_BEND * RAD)) * 100 : 0;

/** Everything load.js needs. The defaults on the page are placeholders, not measurements. */
function loadSettings() {
  const n = id => Math.max(0.001, Number($(id).value) || 0);
  const fine = [n('fineHip') / 100, n('fineHip') / 100, n('fineKnee') / 100];
  return { loaded: $('loadOn').checked, fine, shock: n('shock'), bodyWeight: n('weight'), weight: n('weight') + 6 * n('legWeight'), sag: n('sag') / 10 + hipGive(n('hipForce'), n('weight') + 6 * n('legWeight')), hipStop: hipStop(n('hipForce')), damping: n('damping') / 1000, legWeight: n('legWeight'), amps: [n('amps270'), n('amps180'), n('amps270')], volts: [n('volts270'), n('volts180'), n('volts270')], speeds,
           stall: [n('stall270') * KGCM, n('stall180') * KGCM, n('stall270') * KGCM] };
}

// ================ 2. each control tick ================
let model = null;    // skeleton and servo setup, sent once per run
const WATCH = location.search.startsWith('?tile='); // one tile of the split screen, see tile()
let frames = [];     // the last KEEP ticks, oldest first
let cursor = null;   // index of the tick being viewed, or null for the newest
let speeds = [1e9, 1e9, 1e9];
let peaks = null;    // running drift statistics since the last reset
const clearPeaks = () => peaks = newPeaks();
clearPeaks();
let settings = null; // from loadSettings()

/** Fill in tick `f` (see physics.js) with the settings and the floor of this page. */
const share = () => Object.assign(state, { model, peaks, settings, speeds, flatFloor, fieldFloor, bumps: flatFloor || $('showBumps').checked });
const analyse = (...ticks) => { share(); work(...ticks); };
const analyseStep = (...a) => { share(); workStep(...a); };

/** Replay the stored commands, for example to compare servo speeds on the very same walk. */
function replay() {
  speeds = servoSpeeds(); settings = loadSettings(); clearPeaks();
  frames.forEach((f, i) => analyse(f, frames[i - 1], frames[i - 12], frames[i - WINDOW], frames[i - 2 * WINDOW]));
  dirty = true;
}
for (const id of ['speed270', 'speed180', 'limitOn', 'loadOn', 'showBumps', 'weight', 'legWeight', 'sag', 'hipForce', 'damping', 'stall270', 'stall180', 'amps270', 'amps180', 'volts270', 'volts180', 'fineHip', 'fineKnee', 'shock']) $(id).addEventListener('change', replay);
$('driftReset').onclick = () => { clearPeaks(); dirty = true; };

/** One row per control tick: joint angles, loads and foot drift for every leg. */
$('csv').onclick = () => {
  const cols = LEG_NAMES.flatMap(n => [...JOINTS.flatMap(j => [`${n} ${j} commanded deg`, `${n} ${j} actual deg`, `${n} ${j} torque Nm`, `${n} ${j} jolt Nm/s`, `${n} ${j} W`]), `${n} foot drift cm`]);
  const rows = frames.map(f => [f.n, f.ms, ...LEG_NAMES.flatMap((_, i) => [...JOINTS.flatMap((_, k) => [f.wanted[i][k].toFixed(3), f.joints[i][k].toFixed(3), f.torque[i][k].toFixed(4), f.jolt[i][k].toFixed(3), f.watts[i][k].toFixed(3)]), f.drift[i].toFixed(4)])].join(','));
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([['tick,ms,' + cols.join(','), ...rows].join('\n')], { type: 'text/csv' }));
  a.download = 'numa-recording.csv'; a.click(); setTimeout(() => URL.revokeObjectURL(a.href), 1000);
};

// ================ 3. messages ================
let paused = false, dirty = true; // dirty: something changed, so the next animation frame redraws
const logLines = [];
const handlers = {
  // A new run of the robot program started: rebuild the skeleton from its numbers.
  model(m) {
    if (player) stopWatching();
    prepareModel(m);
    model = m; frames = []; cursor = null; speeds = servoSpeeds(); settings = loadSettings(); clearPeaks(); buildRobot();
  },
  // One control tick, every 8 ms of robot time.
  tick(f) {
    if (!model || player) return;
    analyse(f, frames.at(-1), frames.at(-12), frames.at(-WINDOW), frames.at(-2 * WINDOW));
    frames.push(f);
    if (frames.length > KEEP) { frames.shift(); if (cursor > 0) cursor--; }
    dirty = true;
  },
  face(f) { drawFace(f.c); },
  log(l) {
    logLines.push(...l.lines); logLines.splice(0, Math.max(0, logLines.length - 200));
    $('lograte').textContent = `${Math.round(l.count / Math.max(l.secs, 0.2))} lines/s`;
    if ($('log').parentElement.open) { $('log').textContent = logLines.join('\n'); $('log').scrollTop = 1e9; }
  },
  build(b) { $('warnings').textContent = b.text || 'None'; $('warncount').textContent = (b.text.match(/warning:/g) || []).length; },
  status(s) {
    const names = { building: 'Compiling', running: 'Running', error: 'Does not compile', stopped: 'Stopped' };
    $('state').textContent = names[s.state] || s.state; $('state').className = 'state ' + s.state;
    $('git').textContent = `${s.program} at ${s.git}${s.edited ? ', with local edits' : ''}`;
    $('error').hidden = !(s.state === 'error' || s.state === 'stopped');
    $('error').textContent = s.detail + (s.state === 'error' ? '\n\nThe last version that compiled is still running.' : '');
    // A fresh program knows nothing of the old speed or stick positions.
    if (s.state === 'running') { send(`rate ${$('rate').value}`); setPaused(false); axes.clear(); setStick('look', 0, 0); }
  },
};
const source = WATCH ? {} : new EventSource('/events'); // a tile has no robot of its own
source.onmessage = e => { const m = JSON.parse(e.data); handlers[m.t]?.(m); };
source.onerror = () => { $('state').textContent = 'Simulator not running'; $('state').className = 'state stopped'; };

/** Send command lines to the robot program. One request at a time keeps them in order. */
let outbox = [], sending = false;
async function send(...lines) {
  if (WATCH) return;
  outbox.push(...lines);
  if (sending) return;
  sending = true;
  while (outbox.length) {
    const body = outbox.join('\n'); outbox = [];
    try { await fetch('/cmd', { method: 'POST', body }); } catch { /* server gone; the status shows it */ }
  }
  sending = false;
}
$('restart').onclick = () => fetch('/restart', { method: 'POST' });

// ================ 4. gamepad ================
// Everything below ends up as the raw Linux input events the 8BitDo pad produces ("ev type code
// value"), so the robot's own gamepad.cpp does the debouncing, combos and stick shaping.
const KEY = { A: 304, B: 305, X: 307, Y: 308, LB: 310, RB: 311, Minus: 314, Plus: 315, Star: 316, L3: 317, R3: 318 };
const HAT = { Left: [16, -1], Right: [16, 1], Up: [17, -1], Down: [17, 1] }; // the arrow pad is two axes
const wait = ms => new Promise(r => setTimeout(r, ms));

const press = (b, down) => HAT[b] ? send(`ev 3 ${HAT[b][0]} ${down ? HAT[b][1] : 0}`) : send(`ev 1 ${KEY[b]} ${down ? 1 : 0}`);

// gamepad.cpp ignores any change within 50 ms of the previous one, including a release, which
// would leave the button stuck down. Keyboard and mouse presses are spaced out to avoid that.
// A real pad further down is passed through as it is.
const lanes = {};
const pressSafely = (b, down) => { const id = HAT[b]?.[0] ?? b; return lanes[id] = (lanes[id] ?? Promise.resolve()).then(() => { press(b, down); return wait(70); }); };

/** Click a button, optionally while holding another: tap('Up', 'A') is the pad's A+Up combo. */
let taps = Promise.resolve();
const tap = (b, hold) => taps = taps.then(async () => {
  if (hold) await pressSafely(hold, true);
  await pressSafely(b, true); await pressSafely(b, false);
  if (hold) await pressSafely(hold, false);
});

/** Move an axis, skipping repeats of the same value. */
const axes = new Map();
function axis(code, v) { v = Math.round(v); if ((axes.get(code) ?? 0) !== v) { axes.set(code, v); send(`ev 3 ${code} ${v}`); } }

/** Set the walk ('move') or look stick. x is right and y is up, both from -1 to 1. */
function setStick(id, x, y) {
  const base = id === 'move' ? 0 : 3;
  axis(base, x * 32767); axis(base + 1, -y * 32767); // pads report down as positive
  $(id).firstElementChild.style.transform = `translate(${x * 34}px,${-y * 34}px)`;
}
function setTrigger(id, v) { axis(id === 'lt' ? 2 : 5, v * 255); $(id).value = v * 255; }

// --- Mouse sticks. Walk springs back when released; look stays where you leave it.
for (const id of ['move', 'look']) {
  const el = $(id);
  const drag = e => {
    if (!el.hasPointerCapture(e.pointerId)) return;
    const r = el.getBoundingClientRect();
    const x = (e.clientX - r.left - r.width / 2) / 34, y = -(e.clientY - r.top - r.height / 2) / 34;
    const m = Math.max(1, Math.hypot(x, y)); setStick(id, x / m, y / m);
  };
  el.onpointerdown = e => { el.setPointerCapture(e.pointerId); drag(e); };
  el.onpointermove = drag;
  if (id === 'move') el.onpointerup = el.onpointercancel = () => setStick('move', 0, 0);
}
$('lookReset').onclick = $('look').ondblclick = () => setStick('look', 0, 0);
for (const id of ['lt', 'rt']) {
  $(id).oninput = () => setTrigger(id, $(id).value / 255);
  $(id).onchange = () => setTrigger(id, 0);
}

// --- One-click buttons for what the robot code binds to each combo.
const BUTTONS = [
  ['Next walk cycle', 'X+Left'], ['Lock walking', 'LB'],
  ['Raise body', 'A+Up'], ['Lock look', 'RB'],
  ['Lower body', 'A+Down'], ['Light on or off', 'Y'],
  ['Widen stance', 'A+Right'], ['Strobe', 'Y+Left'],
  ['Narrow stance', 'A+Left'], ['Brighter', 'Y+Up'],
  ['Return to zero', 'X'], ['Dimmer', 'Y+Down'],
];
for (const [name, combo] of BUTTONS) {
  const b = document.createElement('button'), [first, second] = combo.split('+');
  b.innerHTML = `${name}<small>${combo}</small>`; b.dataset.combo = combo;
  b.onclick = () => { second ? tap(second, first) : tap(first); b.blur(); };
  $('buttons').append(b);
}

// --- Keyboard, live only while the joystick is "picked up" (mouse inside the box).
const STICK_KEYS = ['w', 'a', 's', 'd', 'q', 'e'];
// Arrows on their own act as A + arrow, the combos used most. While another pad button is held (for
// example 4 for Y), they are the plain arrow pad, so combos like Y+Up still work.
const ARROWS = { arrowup: 'Up', arrowdown: 'Down', arrowleft: 'Left', arrowright: 'Right' };
const PAD_KEYS = { 1: 'A', 2: 'B', 3: 'X', 4: 'Y', 5: 'LB', 6: 'RB' };
$('padkeys').innerHTML = '<span><b>↑ ↓</b> height</span><span><b>← →</b> stance</span>' + [1, 2, 3, 4, 5, 6].map(k => `<span><b>${k}</b> ${PAD_KEYS[k]}</span>`).join('');
const held = new Set();
let pickedUp = false;

function applyStickKeys() {
  const pair = (plus, minus) => (held.has(plus) ? 1 : 0) - (held.has(minus) ? 1 : 0);
  setStick('move', pair('d', 'a'), pair('w', 's'));
  setTrigger('lt', held.has('q') ? 1 : 0); setTrigger('rt', held.has('e') ? 1 : 0);
}
function letGo() { // release every key, as if the pad was put down
  if (!held.size) return;
  for (const k of held) if (PAD_KEYS[k]) pressSafely(PAD_KEYS[k], false);
  held.clear(); applyStickKeys();
}
function setPickedUp(on) {
  pickedUp = on; $('pickup').classList.toggle('held', on);
  $('pickupTitle').textContent = on ? 'Joystick in hand' : 'Pick up joystick';
  $('pickupHint').textContent = on ? 'Keyboard steering is on until the mouse leaves' : 'Move the mouse in here to steer with the keyboard';
  if (on) document.activeElement?.blur(); else letGo();
}
$('pickup').addEventListener('pointerenter', () => setPickedUp(true));
$('pickup').addEventListener('pointerleave', () => setPickedUp(false));
addEventListener('blur', letGo);
addEventListener('keydown', e => {
  const k = e.key.toLowerCase();
  if (!pickedUp || e.ctrlKey || e.altKey || e.metaKey || !(STICK_KEYS.includes(k) || PAD_KEYS[k] || ARROWS[k])) return;
  e.preventDefault(); // no page scrolling with the arrows while steering
  if (e.repeat || held.has(k)) return;
  if (ARROWS[k]) return void tap(ARROWS[k], [...held].some(h => PAD_KEYS[h]) ? null : 'A');
  held.add(k);
  PAD_KEYS[k] ? pressSafely(PAD_KEYS[k], true) : applyStickKeys();
});
addEventListener('keyup', e => {
  const k = e.key.toLowerCase();
  if (held.delete(k)) PAD_KEYS[k] ? pressSafely(PAD_KEYS[k], false) : applyStickKeys();
});

// --- A real pad plugged into this PC, in the browser's standard layout.
const REAL_PAD = ['A', 'B', 'X', 'Y', 'LB', 'RB', null, null, 'Minus', 'Plus', 'L3', 'R3', 'Up', 'Down', 'Left', 'Right', 'Star'];
let padWas = null;
function readPad() {
  const p = [...navigator.getGamepads()].find(g => g?.connected && g.mapping === 'standard');
  if (!p) { if (padWas) { padWas = null; $('pad').textContent = 'No gamepad connected to this PC'; } return; }
  const now = { b: p.buttons.map(b => b.pressed), a: [...p.axes.slice(0, 4), p.buttons[6].value, p.buttons[7].value] };
  if (!padWas) { padWas = { b: now.b.map(() => false), a: now.a.map(() => 0) }; $('pad').textContent = `Gamepad: ${p.id.split('(')[0]}`; }
  REAL_PAD.forEach((name, i) => { if (name && now.b[i] !== undefined && now.b[i] !== padWas.b[i]) press(name, now.b[i]); });
  const moved = i => Math.abs(now.a[i] - padWas.a[i]) > 0.004; // only when moved, so mouse and keys still work
  if (moved(0) || moved(1)) setStick('move', now.a[0], -now.a[1]);
  if (moved(2) || moved(3)) setStick('look', now.a[2], -now.a[3]);
  if (moved(4)) setTrigger('lt', now.a[4]);
  if (moved(5)) setTrigger('rt', now.a[5]);
  now.a = now.a.map((v, i) => moved(i) ? v : padWas.a[i]);
  padWas = now;
}

// ================ 5. time controls ================
// Pausing stops the robot program's clock, not just the picture.
function setPaused(p) { paused = p; $('pause').textContent = p ? 'Resume' : 'Pause'; $('pause').classList.toggle('on', p); }
$('pause').onclick = () => { if (player) { setPaused(!paused); if (!paused) player.at = frames[cursor]?.ms ?? player.at; return; } setPaused(!paused); if (!paused) cursor = null; send(`pause ${paused ? 1 : 0}`); dirty = true; };
$('step').onclick = () => { if (player) { setPaused(true); cursor = Math.min(frames.length - 1, cursor + 1); dirty = true; return; } setPaused(true); cursor = null; send('pause 1', 'step 8'); };
$('rate').onchange = () => send(`rate ${$('rate').value}`);
$('live').onclick = () => { if (player) stopWatching(); cursor = null; dirty = true; };

// ================ 6. face screen ================
// Repeats the draw calls face_renderer.cpp made, on an 800 x 480 canvas.
const face = $('face'), fx = face.getContext('2d'), headFace = smallFace(); let shownFace = '';
function drawFace(cmds) {
  const now = JSON.stringify(cmds); if (now === shownFace) return;
  shownFace = now; paintFace(fx, cmds); headFace.paint(cmds);
  if (faceTex) faceTex.needsUpdate = true; // the same picture is on the robot's head
  dirty = true;
}

// ================ 7. 3D view ================
THREE.Object3D.DEFAULT_UP.set(0, 0, 1); // +Z is up, as in the robot code
const view = $('view'), scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(38, 1, 1, 2000);
const gl = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' }) // the fast graphics chip, on a laptop with two;
scene.background = new THREE.Color('#15191c'); gl.shadowMap.enabled = true; view.append(gl.domElement);
const orbit = new OrbitControls(camera, gl.domElement);
orbit.maxPolarAngle = 1.65; orbit.addEventListener('change', () => dirty = true);
scene.add(new THREE.HemisphereLight('#dfeef2', '#3a3f3c', 1.6));
const sun = new THREE.DirectionalLight('#fff', 2.2); sun.castShadow = true; sun.shadow.mapSize.set(2048, 2048);
Object.assign(sun.shadow.camera, { left: -70, right: 70, top: 70, bottom: -70, far: 260 }); scene.add(sun, sun.target);

const mat = (color, more) => new THREE.MeshStandardMaterial({ color, roughness: 0.65, metalness: 0.1, ...more });
function mesh(parent, geo, material) { const m = new THREE.Mesh(geo, material); m.castShadow = true; parent.add(m); return m; }

// --- Ground: a flat floor with a 10 cm grid, and the cube bumps.
const floor = new THREE.Mesh(new THREE.PlaneGeometry(900, 900), mat('#23292d', { roughness: 1 })); floor.receiveShadow = true;
const grid = new THREE.GridHelper(900, 90, '#4a565d', '#343d43'); grid.rotation.x = Math.PI / 2; grid.position.z = 0.03;
const bumps = new THREE.Group(); scene.add(floor, grid, bumps);
for (const [x, y, side, top] of BUMPS) { const m = mesh(bumps, new THREE.BoxGeometry(side, side, top), mat('#6f7f86')); m.position.set(x, y, top / 2); m.receiveShadow = true; }
// The benchmark's field of small bumps, drawn as one mesh. Only the part around the robot is there: it is
// laid out again when the robot has walked on.
const reach = Math.ceil(560 / BUMP.cell), tint = new THREE.Color();
const field = new THREE.InstancedMesh(new THREE.BoxGeometry(BUMP.side, BUMP.side, BUMP.height), mat('#ffffff'), 4 * reach * reach);
field.receiveShadow = true; field.visible = false; field.frustumCulled = false; scene.add(field);
function layField(ci, cj) {
  const { cell, height } = BUMP, at = new THREE.Matrix4(); let n = 0;
  for (let i = ci - reach; i < ci + reach; i++) for (let j = cj - reach; j < cj + reach; j++) if (hasBump(i, j)) {
    // One in ten has a bright colour of its own: marks the eye can follow, so the floor never seems to stand still
    const r = Math.sin(i * 12.9 + j * 78.2) * 43758.5, mark = r - Math.floor(r); field.setColorAt(n, tint.set(mark < 0.1 ? ['#e0a030', '#3fa7d6', '#d1495b', '#8bc34a'][Math.floor(mark * 40)] : '#6f7f86'));
    field.setMatrixAt(n++, at.makeTranslation((i + 0.5) * cell, (j + 0.5) * cell, height / 2));
  }
  field.count = n; field.instanceMatrix.needsUpdate = true; if (field.instanceColor) field.instanceColor.needsUpdate = true; field.middle = [ci, cj];
}
layField(0, 0);

// --- Sticks: a unit cylinder stretched between two points.
const stick = (parent, r, material) => mesh(parent, new THREE.CylinderGeometry(r, r, 1, 12), material);
const along = new THREE.Vector3(0, 1, 0), va = new THREE.Vector3(), vb = new THREE.Vector3();
function stretch(m, a, b) {
  va.set(...a); vb.set(...b); m.position.copy(va).add(vb).multiplyScalar(0.5);
  vb.sub(va); m.scale.y = vb.length() || 1e-3; m.quaternion.setFromUnitVectors(along, vb.normalize());
}

let faceTex = null, bot = null;
/** Build the robot once per run. Groups: root (travel) > lean (resting on the ground) > body (pose). */
function buildRobot() {
  if (bot) scene.remove(bot.root);
  const root = new THREE.Group(), lean = new THREE.Group(), body = new THREE.Group(), plan = new THREE.Group();
  scene.add(root); root.add(lean); lean.add(body, plan);

  // Body: one big hexagon with a corner at each leg. The bottom radius, bottom height and hip
  // height are from the code; the top is a guess, because the code does not mention it.
  const b = model.body, hipRadius = Math.hypot(...legPoints(model, 0, [0, 0, 90])[0].slice(0, 2)), top = b.hipPlane + 3;
  const hex = mesh(body, new THREE.CylinderGeometry(hipRadius, b.radius, top - b.bottom, 6), mat('#c3cccf', { flatShading: true }));
  hex.rotation.set(Math.PI / 2, Math.PI / 6, 0); hex.position.z = (top + b.bottom) / 2;

  // Head: a panel showing the face screen on the pan and tilt servos. See head.js.
  const { pan, tilt, texture } = buildHead(headFace, top); body.add(pan); faceTex = texture;

  // The two lights the code drives by PWM.
  const lamps = [-1, 1].map(side => {
    const m = mesh(body, new THREE.SphereGeometry(1.4, 16, 12), mat('#eee', { emissive: '#fff2cc', emissiveIntensity: 0 })); m.position.set(side * 5, 15, -5);
    const spot = new THREE.SpotLight('#fff2cc', 0, 220, 0.5, 0.6, 1); spot.position.set(side * 5, 17, -5); spot.target.position.set(side * 6, 60, -14); body.add(spot, spot.target);
    return { m, spot };
  });

  const legs = model.legs.map((_, i) => {
    const c = LEG_COLORS[i], ghost = new THREE.MeshBasicMaterial({ color: '#fff', transparent: true, opacity: 0.35 });
    const circle = Array.from({ length: 49 }, (_, k) => new THREE.Vector3(model.stepRadius * Math.cos(k * Math.PI / 24), model.stepRadius * Math.sin(k * Math.PI / 24), 0.1));
    const line = () => { const l = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: c })); l.frustumCulled = false; plan.add(l); return l; };
    const area = line(); area.geometry.setFromPoints(circle);
    const target = mesh(plan, new THREE.SphereGeometry(0.8, 12, 8), new THREE.MeshBasicMaterial({ color: c, wireframe: true })); target.castShadow = false;
    const leg = {
      sticks: [0, 1, 2].map(() => stick(body, BONE, mat(c))),                                   // hip link, upper leg, lower leg
      joints: [0, 1, 2].map(k => mesh(body, new THREE.SphereGeometry(k === 2 ? KNEE : BONE * 1.2, 16, 12), mat('#3e484e'))),
      foot: mesh(body, new THREE.SphereGeometry(FOOT, 24, 16), mat(c)),
      ghosts: [0, 1, 2].map(() => stick(body, 0.22, ghost)),                                    // where the code wants the leg
      ghostFoot: mesh(body, new THREE.SphereGeometry(FOOT, 12, 8), new THREE.MeshBasicMaterial({ color: '#fff', wireframe: true, transparent: true, opacity: 0.35 })),
      area, target, trail: line(),                                                             // planner overlay
    };
    for (const g of [...leg.ghosts, leg.ghostFoot]) g.castShadow = false;
    return leg;
  });
  bot = { root, lean, body, plan, pan, tilt, lamps, legs };
}

// --- Camera. It follows the robot; the buttons pick a direction. The robot's front is +Y.
let anchor = [0, 0];
function aim(x, y, z) { orbit.target.set(...anchor, 6); camera.position.set(anchor[0] + x, anchor[1] + y, 6 + z); orbit.update(); dirty = true; }
$('camFree').onclick = () => aim(85, 95, 65); $('camSide').onclick = () => aim(140, 0, 6);
$('camFront').onclick = () => aim(0, 140, 14); $('camTop').onclick = () => aim(0, -0.5, 170);
$('camFree').onclick();
$('showPlan').onchange = $('showGhost').onchange = () => dirty = true;
// Carry on from the start position, keeping the recorded history where it was.
$('home').onclick = () => { const f = frames.at(-1); if (f) { f.pose = { x: 0, y: 0, yaw: 0 }; cursor = null; dirty = true; } };


/** Put every part of the drawing where tick `f` says it is. */
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1), DEG = Math.PI / 180;
const CALM = new THREE.Color('#3e484e'), HOT = new THREE.Color('#ff3b1f');
const turn = (axisVec, deg) => new THREE.Quaternion().setFromAxisAngle(axisVec, deg * DEG);
function pose(f, index) {
  const { root, lean, body, plan, legs } = bot;
  root.position.set(f.pose.x, f.pose.y, 0); root.rotation.z = f.pose.yaw;
  lean.position.z = f.rest[0]; lean.quaternion.setFromUnitVectors(Z, new THREE.Vector3(-f.rest[1], -f.rest[2], 1).normalize());
  const [x, y, z, heading, azimuth, polar] = f.body;
  body.position.set(x, y, z); body.quaternion.copy(turn(Z, heading + azimuth)).multiply(turn(Y, polar)).multiply(turn(Z, -azimuth));

  const showGhost = $('showGhost').checked;
  f.legs.forEach((p, i) => {
    const L = legs[i], g = f.ghost[i];
    L.sticks.forEach((s, k) => stretch(s, p[k], p[k + 1])); L.joints.forEach((s, k) => s.position.set(...p[k]));
    // Knees turn red with load, up to the servo's stall torque.
    const load = Math.min(1, f.stall[i][2]);
    L.joints[2].material.color.lerpColors(CALM, HOT, load);
    L.foot.position.set(...footCentre(p[2], p[3]));
    // A leg with bad footing turns white and its foot red
    const bad = f.bad[i];
    L.sticks.forEach(s => s.material.color.set(bad ? '#ffffff' : LEG_COLORS[i])); L.foot.material.color.set(bad ? '#ff2a1a' : LEG_COLORS[i]);
    L.foot.scale.setScalar(bad ? 1.3 : 1);
    // Parts that touch something turn magenta
    for (const [a, m, b, n] of f.touches) for (const [leg, part] of [[a, m], [b, n]]) if (leg === i) ({ 'upper leg': L.sticks[1], 'lower leg': L.sticks[2], knee: L.joints[2], foot: L.foot })[part].material.color.set('#ff2bd6');
    L.ghosts.forEach((s, k) => { s.visible = showGhost; stretch(s, g[k], g[k + 1]); });
    L.ghostFoot.visible = showGhost; L.ghostFoot.position.set(...footCentre(g[2], g[3]));
    if ($('showPlan').checked) {
      L.area.position.set(...f.feet[i].c, 0); L.target.position.set(...f.feet[i].p);
      const pts = []; for (let k = Math.max(0, index - 190); k <= index; k += 3) pts.push(new THREE.Vector3(...frames[k].tips[i]));
      L.trail.geometry.dispose(); L.trail.geometry = new THREE.BufferGeometry().setFromPoints(pts);
    }
  });
  plan.visible = $('showPlan').checked; bumps.visible = !flatFloor && $('showBumps').checked;

  bot.pan.quaternion.copy(turn(Z, servoDeg(model, f.pwm, model.face[0]))); bot.tilt.quaternion.copy(turn(X, servoDeg(model, f.pwm, model.face[1]) - FACE_STRAIGHT));
  bot.lamps.forEach((l, k) => { const [b, ch] = model.face[2 + k], duty = f.pwm[b][ch] / 4095; l.m.material.emissiveIntensity = duty * 3; l.spot.intensity = duty * 400; });

  // Move the camera, light, floor and grid along with the robot.
  const dx = f.pose.x - anchor[0], dy = f.pose.y - anchor[1]; anchor = [f.pose.x, f.pose.y];
  camera.position.x += dx; camera.position.y += dy; orbit.target.x += dx; orbit.target.y += dy;
  sun.position.set(anchor[0] + 50, anchor[1] + 30, 110); sun.target.position.set(...anchor, 0);
  const cell = anchor.map(v => Math.round(v / BUMP.cell));
  if (field.visible && Math.hypot(cell[0] - field.middle[0], cell[1] - field.middle[1]) > reach / 3) layField(...cell);
  floor.position.set(...anchor, 0); grid.position.x = Math.round(anchor[0] / 10) * 10; grid.position.y = Math.round(anchor[1] / 10) * 10;
}

// ================ 8. numbers and charts ================
function readouts(f) {
  const drift = Math.max(...f.drift), ik = Math.max(...f.ikError), standing = f.down.filter(Boolean).length;
  const limits = f.atLimit.flatMap((j, i) => j.map((hit, k) => hit && `${LEG_NAMES[i]} ${JOINTS[k]}`)).filter(Boolean);
  const rows = [ // label, value, is it a problem
    ['Walk cycle', `${f.groups.length} groups${f.zero ? ', returning to zero' : ''}`],
    ['Travel speed', `${f.speed.toFixed(1)} cm/s`],
    ['Body height', `${f.body[2].toFixed(1)} cm (goal ${f.goalZ.toFixed(1)})`],
    ['On the ground', `${standing} ${standing === 1 ? 'foot' : 'feet'}${f.belly ? ' and the belly' : ''}`, f.belly || standing < 3],
    ['Foot scrub', `${f.slip.toFixed(1)} cm/s`, f.slip > 3],
    ['Foot drift now', `${drift.toFixed(2)} cm`, drift > 1],
    ['IK miss', `${ik.toFixed(2)} cm`, ik > 0.5],
    ['Power', `${f.power.toFixed(1)} W estimated`],
    ['Servos at limit', limits.length ? limits.join(', ') : 'none', limits.length > 0],
  ];
  $('checks').innerHTML = rows.map(([a, b, bad]) => `<dt>${a}</dt><dd class="${bad ? 'bad' : ''}">${b}</dd>`).join('');

  const name = i => `<td style="color:${LEG_COLORS[i]}">${LEG_NAMES[i]}</td>`;
  $('drift').innerHTML = '<tr><th>Foot drift, cm</th><th>Now</th><th>Peak</th><th>RMS</th></tr>' +
    f.drift.map((d, i) => `<tr>${name(i)}<td>${d.toFixed(2)}</td><td>${peaks.foot[i].toFixed(2)}</td><td>${Math.sqrt(peaks.sumSq[i] / Math.max(1, peaks.n)).toFixed(2)}</td></tr>`).join('') +
    `<tr><th>Peak by joint</th>${JOINTS.map(j => `<th>${j}</th>`).join('')}</tr>` +
    `<tr><td>Joint lag, deg</td>${peaks.lag.map(v => `<td>${v.toFixed(1)}</td>`).join('')}</tr>` +
    `<tr><td>Speed asked, deg/s</td>${peaks.need.map((v, k) => `<td class="${v > speeds[k] ? 'bad' : ''}">${v.toFixed(0)}</td>`).join('')}</tr>` +
    `<tr><td>Servo can do</td>${speeds.map(v => `<td>${v > 1e8 ? 'any' : v.toFixed(0)}</td>`).join('')}</tr>`;

  const row = (label, list, digits, bad = () => false) => `<tr><td>${label}</td>${list.map((v, k) => `<td class="${bad(k) ? 'bad' : ''}">${v.toFixed(digits)}</td>`).join('')}</tr>`;
  $('load').innerHTML = '<tr><th>Knees</th><th>Now, N·m</th><th>Peak, N·m</th><th>Peak jolt, N·m/s</th></tr>' +
    f.torque.map((t, i) => `<tr>${name(i)}<td>${Math.abs(t[2]).toFixed(2)}</td><td>${peaks.knee[i].toFixed(2)}</td><td>${peaks.kneeJolt[i].toFixed(0)}</td></tr>`).join('') +
    `<tr><th>Peak by joint</th>${JOINTS.map(j => `<th>${j}</th>`).join('')}</tr>` +
    row('Joint torque, N·m', peaks.torque, 2) +
    row('Gear ratio, servo to joint', model.legs[0].ratio.map(Math.abs), 2) +
    row('Servo torque, kg·cm', peaks.servoTorque.map(v => v / KGCM), 1) + row('Servo speed, deg/s', peaks.servoRate, 0) +
    row('Servo torque, % of stall', peaks.stall.map(v => v * 100), 0, k => peaks.stall[k] > 0.5) +
    row('Joint jolt, N·m/s', peaks.jolt, 0) + row('Jerk, 1000 deg/s³', peaks.jerk.map(v => v / 1000), 0) +
    `<tr><th>Power</th><th>Now</th><th>Average</th><th>Peak</th></tr>` + row('All leg servos, W', [f.power, peaks.joules / (peaks.secs || 1), peaks.watts], 1);

  // Torque pulses: how close each joint is now, how often it crossed, and the last few crossings.
  const count = f.pulse.map(row => row.map(() => 0)); for (const c of peaks.crossings) count[c.leg][c.joint]++;
  $('pulses').innerHTML = `<tr><th>Now % of limit, times crossed</th>${JOINTS.map(j => `<th>${j}</th>`).join('')}</tr>` +
    f.pulse.map((p, i) => `<tr>${name(i)}${p.map((v, k) => `<td class="${count[i][k] ? 'bad' : ''}">${(v.level * 100).toFixed(0)}, ${count[i][k]}</td>`).join('')}</tr>`).join('') +
    peaks.crossings.slice(-3).reverse().map(c => `<tr><td colspan="4" class="muted">${pulseText(c)}</td></tr>`).join('');

  $('joints').innerHTML = `<tr><th>Degrees</th>${JOINTS.map(j => `<th>${j}</th>`).join('')}</tr>` +
    f.joints.map((j, i) => `<tr>${name(i)}${j.map((d, k) => `<td class="${f.atLimit[i][k] ? 'bad' : ''}">${d.toFixed(1)}</td>`).join('')}</tr>`).join('') +
    `<tr><td>Range</td>${JOINTS.map((_, k) => `<td class="muted">${jointRange(model, 0, k).map(v => v.toFixed(0)).join(' to ')}</td>`).join('')}</tr>` +
    `<tr><td>Head pan, tilt</td><td>${servoDeg(model, f.pwm, model.face[0]).toFixed(1)}</td><td>${(servoDeg(model, f.pwm, model.face[1]) - FACE_STRAIGHT).toFixed(1)}</td><td class="muted">asked ${f.face.map(v => v.toFixed(0)).join(', ')}</td></tr>`;
  for (const b of $('buttons').children) b.classList.toggle('on', { LB: f.lock[0], RB: f.lock[1], Y: f.light[0], 'Y+Left': f.light[0] === 2 }[b.dataset.combo] > 0);
}

/** One line about a torque pulse, for lists. */
const pulseText = ({ leg, joint, pulse }) => `${(pulse.from / 1000).toFixed(2)} s, ${LEG_NAMES[leg]} ${JOINTS[joint]}: up to ${(pulse.peak / KGCM).toFixed(0)} kg·cm at the servo, ${pulse.ms.toFixed(0)} ms above the limit`;

// Top: a bar per leg while its foot is on the ground. Bottom: the chosen measurement per leg, same colours.
const METRICS = { // lower chart: label, unit, value for leg i
  drift: ['Drift', 'cm', (f, i) => f.drift[i]], knee: ['Knee torque', 'N·m', (f, i) => Math.abs(f.torque[i][2])],
  pulse: ['Torque pulse', '% of limit', (f, i) => Math.max(...f.pulse[i].map(p => p.level)) * 100],
  jolt: ['Knee jolt', 'N·m/s', (f, i) => Math.abs(f.jolt[i][2])], power: ['Leg power', 'W', (f, i) => f.watts[i][0] + f.watts[i][1] + f.watts[i][2]],
};
$('metric').onchange = () => dirty = true;
const gait = $('gait'), gx = gait.getContext('2d'), LABEL = 78, BARS = 84;
function drawCharts(index) {
  const d = devicePixelRatio, w = gait.clientWidth, h = gait.clientHeight;
  if (gait.width !== Math.round(w * d) || gait.height !== Math.round(h * d)) { gait.width = Math.round(w * d); gait.height = Math.round(h * d); }
  gx.setTransform(d, 0, 0, d, 0, 0); gx.clearRect(0, 0, w, h);
  gx.font = '11px "Segoe UI",sans-serif'; gx.textBaseline = 'middle';
  const n = frames.length, row = BARS / 6, px = (w - LABEL) / Math.max(KEEP, n), x0 = w - n * px;
  for (let i = 0; i < 6; i++) {
    gx.fillStyle = '#93a1a8'; gx.fillText(LEG_NAMES[i], 0, i * row + row / 2);
    gx.fillStyle = '#15191c'; gx.fillRect(LABEL, i * row + 1, w - LABEL, row - 2);
    gx.fillStyle = LEG_COLORS[i];
    for (let s = 0, e; s < n; s = e) {
      e = s; while (e < n && frames[e].down[i] === frames[s].down[i]) e++;
      if (frames[s].down[i]) gx.fillRect(x0 + s * px, i * row + 2, (e - s) * px, row - 4);
    }
  }
  const y0 = BARS + 6, ph = h - y0 - 2;
  const [label, units, value] = METRICS[$('metric').value];
  const limit = { knee: settings.fine[2] * settings.stall[2] * Math.abs(model.legs[0].ratio[2]), pulse: 100 }[$('metric').value]; // drawn as a line
  let top = limit ?? 0.5; for (const f of frames) for (let i = 0; i < 6; i++) top = Math.max(top, value(f, i));
  gx.fillStyle = '#15191c'; gx.fillRect(LABEL, y0, w - LABEL, ph);
  gx.fillStyle = '#93a1a8'; gx.fillText(label, 0, y0 + 6); gx.fillText(`${top.toFixed(1)} ${units}`, 0, y0 + 20);
  const every = Math.max(1, Math.floor(1 / px)); // about one point per pixel, keeping each bucket's peak
  for (let i = 0; i < 6; i++) {
    gx.strokeStyle = LEG_COLORS[i]; gx.lineWidth = 1; gx.beginPath();
    for (let s = 0; s < n; s += every) { let v = 0; for (let k = s; k < Math.min(n, s + every); k++) v = Math.max(v, value(frames[k], i)); gx.lineTo(x0 + s * px, y0 + ph - v / top * (ph - 2)); }
    gx.stroke();
  }
  if (limit) { gx.fillStyle = '#ff6b5e'; gx.fillRect(LABEL, y0 + ph - limit / top * (ph - 2), w - LABEL, 1); }
  gx.fillStyle = '#fff'; gx.fillRect(Math.min(w - 2, x0 + index * px), 0, 2, h); // the moment being viewed
}
// Drag on the charts to look at an earlier moment. This pauses the robot program.
const scrub = e => {
  if (!frames.length || !(e.buttons & 1)) return;
  if (!paused) $('pause').click();
  const px = (gait.clientWidth - LABEL) / Math.max(KEEP, frames.length);
  cursor = Math.max(0, Math.min(frames.length - 1, Math.round(frames.length - (gait.clientWidth - e.offsetX) / px))); dirty = true;
};
gait.onpointerdown = e => { gait.setPointerCapture(e.pointerId); scrub(e); }; gait.onpointermove = scrub;

// ================ 9. test route ================
// run.py runs the robot program over the route without waiting for real time and returns every
// control tick. The same code always gives exactly the same ticks, so any difference between two
// results comes from the code. The ticks then go through the same analysis as the live robot.
const GAITS = ['3 legs at a time (default)', '2 legs at a time', '1 leg at a time'];
const crossingsOf = (run, joint) => run.peaks.crossings.filter(c => c.joint === joint).length;
const MEASURES = [ // label, digits, better direction (-1 lower, 1 higher, 0 neither), value from one run
  ['Distance walked, cm', 0, 1, r => r.peaks.cm],
  ['Turned, degrees', 0, 1, r => r.turned],
  ['Average power, W', 1, -1, r => r.peaks.joules / r.peaks.secs],
  ['Energy, J', 0, -1, r => r.peaks.joules],
  ['Energy per metre, J', 0, -1, r => r.peaks.joules / r.peaks.cm * 100],
  ['Hip yaw pulses over the limit', 0, -1, r => crossingsOf(r, 0)],
  ['Hip lift pulses over the limit', 0, -1, r => crossingsOf(r, 1)],
  ['Knee pulses over the limit', 0, -1, r => crossingsOf(r, 2)],
  ['Hip yaw servo torque, kg·cm', 1, -1, r => level(r.frames, (f, i) => f.servoTorque[i][0]) / KGCM],
  ['Hip lift servo torque, kg·cm', 1, -1, r => level(r.frames, (f, i) => f.servoTorque[i][1]) / KGCM],
  ['Knee servo torque, kg·cm', 1, -1, r => level(r.frames, (f, i) => f.servoTorque[i][2]) / KGCM],
  ['Knee joint torque, N·m', 2, -1, r => level(r.frames, METRICS.knee[2])],
  ['Knee jolt, N·m/s', 0, -1, r => level(r.frames, METRICS.jolt[2])],
  ['Hip lift jolt, N·m/s', 0, -1, r => level(r.frames, (f, i) => Math.abs(f.jolt[i][1]))],
  ['Highest servo load, % of stall', 0, -1, r => level(r.frames, (f, i) => Math.max(...f.stall[i])) * 100],
  ['Landing speed, cm/s', 1, -1, r => { const l = r.frames.flatMap(f => f.landing.filter(v => v > 0)); return l.reduce((a, b) => a + b, 0) / (l.length || 1); }],
  ['IK drift, cm', 1, -1, r => level(r.frames, METRICS.drift[2])],
  ['IK miss, cm', 1, -1, r => level(r.frames, (f, i) => f.ikError[i])],
];
/** The level a measurement stays below 99% of the time, taking the worst leg at each moment. */
function level(list, value) {
  const v = list.map(f => Math.max(...f.feet.map((_, i) => value(f, i)))).sort((a, b) => a - b);
  return v[Math.min(v.length - 1, Math.floor(v.length * 0.99))] ?? 0;
}

/**
 * Fetch one run and analyse it, without disturbing the live view. `look` swings the look stick from
 * side to side all along the route, 0 for not at all and 1 for as far as it goes.
 */
async function runRoute(ref, cycle, look = 0) {
  return analyseRoute(await fetchRoute({ ref, cycle, look }));
}

/** Run the robot program over a route and return its telemetry as text. See route_script in run.py. */
async function fetchRoute(options) {
  const reply = await fetch('/route?' + new URLSearchParams(options)), text = await reply.text();
  if (!reply.ok) throw new Error(text);
  return text;
}

/** The benchmark: one line of numbers for each direction walked in a run. Loads are % of the limit.
 *  `most` looks at only the first so many seconds of each direction, to check how long a walk must be. */
function benchmark(text, most = Infinity) { return directions(analyseRoute(text), most); }
function directions(run, most = Infinity) {
  const limit = settings.stall.map((s, k) => s * settings.fine[k]);
  return run.sections.map((s, k) => [s.name, part(run, k).filter((f, _, l) => f.ms - l[0].ms <= most * 1000)]).filter(([name]) => name !== 'Stop').map(([name, list]) => {
    const [a, b] = [list[0], list.at(-1)], secs = (b.ms - a.ms) / 1000, joules = list.reduce((sum, f) => sum + f.power, 0) / list.length * secs;
    const cm = Math.hypot(b.pose.x - a.pose.x, b.pose.y - a.pose.y), feet = list.map(f => f.feet.map(({ p }) => Math.hypot(p[0], p[1])).reduce((x, y) => x + y) / 6);
    return {
      name, load: JOINTS.map((_, j) => level(list, (f, i) => f.servoTorque[i][j]) / limit[j] * 100),
      pulses: JOINTS.map((_, j) => run.peaks.crossings.filter(c => c.joint === j && c.pulse.from >= a.ms && c.pulse.from <= b.ms).length),
      jointWatts: JOINTS.map((_, j) => list.reduce((sum, f) => sum + f.watts.reduce((x, row) => x + row[j], 0), 0) / list.length),
      watts: joules / secs, perMetre: joules / cm * 100, cm, jolt: level(list, METRICS.jolt[2]), drift: level(list, METRICS.drift[2]),
      miss: level(list, (f, i) => f.ikError[i]), height: b.body[2], stance: feet.reduce((x, y) => x + y) / feet.length,
    };
  });
}

/** Analyse the telemetry of one run. The benchmark's runs get bumps on the floor. All get small time steps. */
function analyseRoute(text, fine = FINE) {
  const lines = text.trim().split('\n').map(l => JSON.parse(l)), route = lines.find(l => l.t === 'route');
  const saved = [model, peaks, flatFloor, fieldFloor], bench = route.route === 'benchmark', n = fine;
  try {
    model = lines.find(l => l.t === 'model'); prepareModel(model); flatFloor = !bench; fieldFloor = bench;
    const ticks = lines.filter(l => l.t === 'tick'), step = stepper(n), all = []; share();
    clearPeaks();
    let from = -1;
    for (const tick of ticks) for (const f of step(tick, all.at(-1))) {
      const i = all.push(f) - 1;
      if (from < 0 && f.ms >= route.sections[0].ms) { from = i; clearPeaks(); } // booting does not count
      analyseStep(all, i, n);
      const old = all[i - 16 * n]; if (old) old.mids = old.ghost = old.wanted = old.share = old.accel = old.pwm = null; // saves memory
    }
    const run = { model, peaks, bench, frames: all.slice(from), sections: route.sections, end: route.end };
    // Net turn of each part, added up, so that wobble while walking straight does not count as turning.
    run.turned = run.sections.reduce((sum, _, k) => { const p = part(run, k); return sum + Math.abs(p.at(-1).pose.yaw - p[0].pose.yaw) * 180 / Math.PI; }, 0);
    run.values = MEASURES.map(m => m[3](run));
    return run;
  } finally { [model, peaks, flatFloor, fieldFloor] = saved; }
}

/** The ticks of one part of the route. */
const part = (run, k) => run.frames.filter(f => f.ms >= run.sections[k].ms && f.ms < (run.sections[k + 1]?.ms ?? run.end));

let results = null;
$('route').onclick = async () => {
  const ref = $('routeRef').value.trim() || 'main', button = $('route'); button.disabled = true;
  speeds = servoSpeeds(); settings = loadSettings();
  try {
    const out = { ref, current: [], other: [] };
    for (const [i, g] of GAITS.entries()) {
      $('routeState').textContent = `Running ${g}`;
      out.current.push(await runRoute('', i)); out.other.push(await runRoute(ref, i));
      // Only the default gait is kept in full, for watching; the rest would use a lot of memory.
      if (i) { out.current[i].frames = null; out.other[i].frames = null; }
    }
    results = out; showRoute(); $('watch').disabled = false;
    $('routeState').textContent = `Done. ${((out.current[0].end - out.current[0].sections[0].ms) / 1000).toFixed(0)} s of walking per run.`;
  } catch (e) { $('routeState').textContent = e.message; } finally { button.disabled = false; }
};
const esc = s => s.replace(/[&<>"]/g, c => `&#${c.charCodeAt(0)};`);
function showRoute() {
  const head = `<th>${esc(results.ref)}</th><th>Working</th><th>Change</th>`;
  const cells = (was, now, digits, better) => {
    const change = was ? (now / was - 1) * 100 : now ? Infinity : 0, good = Math.abs(change) < 2 || !better ? '' : change * better > 0 ? 'better' : 'bad';
    return `<td>${was.toFixed(digits)}</td><td>${now.toFixed(digits)}</td><td class="${good}">${change === Infinity ? 'new' : `${change > 0 ? '+' : ''}${change.toFixed(0)}%`}</td>`;
  };
  let html = GAITS.map((g, i) => `<table><tr><th>${g}</th>${head}</tr>` +
    MEASURES.map(([label, digits, better], k) => `<tr><td>${label}</td>${cells(results.other[i].values[k], results.current[i].values[k], digits, better)}</tr>`).join('') + '</table>').join('');
  // Which part of the route is hardest on the knees, default gait.
  html += `<table><tr><th>Knee jolt by part, default gait</th>${head}</tr>` + results.current[0].sections.map((s, k) =>
    `<tr><td>${esc(s.name)}</td>${cells(level(part(results.other[0], k), METRICS.jolt[2]), level(part(results.current[0], k), METRICS.jolt[2]), 0, -1)}</tr>`).join('') + '</table>';
  // Where the torque pulses crossed the limit: per part of the route for every walk cycle, then the worst.
  const inPart = (run, k) => run.peaks.crossings.filter(c => c.pulse.from >= run.sections[k].ms && c.pulse.from < (run.sections[k + 1]?.ms ?? run.end)).length;
  html += GAITS.map((g, i) => `<table><tr><th>Torque pulses over the limit, ${g}</th>${head}</tr>` + results.current[i].sections.map((s, k) =>
    `<tr><td>${esc(s.name)}</td>${cells(inPart(results.other[i], k), inPart(results.current[i], k), 0, -1)}</tr>`).join('') + '</table>').join('');
  const run = results.current[0], where = c => run.sections.filter(s => s.ms <= c.pulse.from).at(-1).name;
  html += '<table><tr><th>Worst torque pulses, working code, default gait</th></tr>' + ([...run.peaks.crossings].sort((a, b) => b.pulse.level - a.pulse.level).slice(0, 5)
    .map(c => `<tr><td>${esc(where(c))}, ${pulseText(c)}</td></tr>`).join('') || '<tr><td>None</td></tr>') + '</table>';
  $('routeOut').innerHTML = html;
}

// --- Watch the working code's run in the 3D view, at the speed chosen below the picture.
let player = null; // { at: robot time shown (ms), last: when it was last moved on }
let resume = null;
$('watch').onclick = () => {
  if (player) return stopWatching();
  const run = results.current[0]; resume = { model, peaks };
  model = run.model; peaks = run.peaks; frames = run.frames; cursor = 0; flatFloor = true;
  player = { at: frames[0].ms, last: null }; setPaused(false); buildRobot(); $('watch').textContent = 'Stop watching'; dirty = true;
};
function stopWatching() {
  player = null; ({ model, peaks } = resume); frames = []; cursor = null; flatFloor = false; setPaused(false);
  buildRobot(); $('watch').textContent = 'Watch it'; send('pause 0'); dirty = true;
}
function advancePlayer(t) {
  if (!paused && player.last !== null) {
    player.at += (t - player.last) * Number($('rate').value);
    while (cursor < frames.length - 1 && frames[cursor + 1].ms <= player.at) cursor++;
    if (cursor === frames.length - 1) setPaused(true);
    $('routeState').textContent = results.current[0].sections.filter(s => s.ms <= frames[cursor].ms).at(-1)?.name ?? '';
    dirty = true;
  }
  player.last = t;
}

// --- One tile of the split screen (watch-simulations.bat, watch.html). It plays one long walk after the
// other, each through several tests, while the robot program is still working it out. Between tests the
// robot only changes its height, stance and walk cycle. Going over to another version of the code needs
// another robot program: that one starts in the background, and takes over where the last one stood.
// player.js works it all out ahead of time, on a processor core of its own; here it is only shown.
let tour = null;       // the walk being played, see play() in tile()
let watchSpeed = 5;
function advanceTour(t) {
  if (!tour.queue.length && tour.over) return tour.finish();
  if (!tour.going && tour.queue.length < 200 && !tour.over) return; // have some in hand before starting
  tour.going = true;
  // After a hidden or slow moment go on from there, instead of rushing through what was missed.
  if (tour.last !== null) tour.at += Math.min(t - tour.last, 100) * watchSpeed;
  tour.last = t;
  let moved = false;
  while (tour.queue.length && tour.queue[0].clock <= tour.at) {
    const f = tour.queue.shift();
    if (f.error) { $('miniNow').textContent = `This did not run: ${f.error}`; continue; }
    if (f.model) { model = f.model; tour.job = tour.jobs[f.job]; buildRobot(); continue; }
    frames.push(f); watchBars(f.bars); moved = true;
    if (f.drawing) tour.drawing = f.drawing;
  }
  if (frames.length > 1000) frames.splice(0, 600); // enough is left for the foot trails
  if (t - tour.told > 200) { tour.told = t; tour.worker.postMessage({ shown: tour.at }); }
  if (!tour.queue.length && frames.length) { if (tour.at > frames.at(-1).clock + 8) window.late = (window.late ?? 0) + 1; tour.at = Math.min(tour.at, frames.at(-1).clock + 8); } // the sums are behind
  if (!moved) return;
  // While the robot stands between two tests, swing the camera round to its front.
  if (/^(Standing|Changing|Looking)/.test(frames.at(-1).part[1])) {
    const x = camera.position.x - orbit.target.x, y = camera.position.y - orbit.target.y;
    const off = frames.at(-1).pose.yaw + Math.PI * 0.35 - Math.atan2(y, x), a = Math.atan2(Math.sin(off), Math.cos(off)) * 0.06;
    camera.position.x = orbit.target.x + x * Math.cos(a) - y * Math.sin(a); camera.position.y = orbit.target.y + x * Math.sin(a) + y * Math.cos(a);
  }
  if (tour.drawing) { drawFace(tour.drawing); tour.drawing = null; }
  showTest(); dirty = true;
}

function tile() {
  document.body.classList.add('mini'); $('mini').hidden = false; settings = loadSettings(); speeds = servoSpeeds();
  flatFloor = true; fieldFloor = true; field.visible = true;
  grid.visible = false; scene.add(path); // the 10 cm grid could move a whole square per picture, and then seemed to stand still
 $('miniFace').append(face);
  $('miniLabel').textContent = 'Starting';
  const home = `http://localhost:${location.port}`, ask = m => parent.postMessage(m, home);
  /** Play the walks of this tile one after the other, over and over if asked. */
  function play(jobs, repeat) {
    tour?.worker.terminate();
    if (!jobs.length) { tour = null; return; }
    const mine = tour = { jobs, job: jobs[0], queue: [], at: 0, last: null, told: 0, over: false, worker: new Worker('player.js', { type: 'module' }), finish: () => { tour = null; ask({ over: true }); } };
    frames = []; cursor = null;
    mine.worker.onmessage = e => { if (e.data.over) mine.over = true; else for (const f of e.data) mine.queue.push(f); };
    mine.worker.onerror = e => { $('miniNow').textContent = `The simulation stopped: ${e.message}`; };
    mine.worker.postMessage({ jobs, repeat, settings, speeds });
  }
  let told = '';
  window.tellTest = key => { if (key !== told) { told = key; ask({ playing: key }); } };
  addEventListener('message', e => {
    if (e.origin !== home) return;
    watchSpeed = e.data.speed;
    if (e.data.jobs) play(e.data.jobs, e.data.repeat);
  });
  ask({ ready: true });
}
// --- The way the robot came, as a line on the floor.
const way = [new THREE.Vector3(0, 0, 0.6)], path = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: '#14dcff' })); path.frustumCulled = false;

// --- Load bars: the busiest leg, as a share of the limit. Green at 0 to red at 100%, then to black at 150%.
const METERS = ['Knee load', 'Knee landing hit', 'Hip up and down', 'Hip sideways', 'Power'].map(name => ({ name, now: 0, peak: 0, since: 0 }));
/** Take in one control tick; the bars show the highest value since the last picture. `values` come from player.js. */
function watchBars(values) { METERS.forEach((m, k) => m.now = Math.max(m.now, values[k])); }
const loadColor = v => v <= 1 ? `hsl(${120 - 120 * v} 85% 45%)` : `hsl(0 85% ${45 * Math.max(0, 1 - (v - 1) / 0.5)}%)`;
function drawBars() {
  const box = $('miniBars'), t = performance.now();
  if (!box.children.length) box.innerHTML = METERS.map(m => `<div><span>${m.name}</span><div class="meter"><b></b><i></i><u></u></div></div>`).join('');
  METERS.forEach((m, k) => {
    m.shown = Math.max(m.now, (m.shown ?? 0) * 0.8); m.now = 0; // a bar drops back smoothly
    if (m.shown >= m.peak || t - m.since > 2000) { m.peak = m.shown; m.since = t; } // the thin line holds a peak for 2 seconds
    const [bar, , peak] = box.children[k].lastChild.children, at = v => `${Math.min(1, v / 1.5) * 100}%`;
    bar.style.width = at(m.shown); bar.style.background = loadColor(m.shown); peak.style.left = at(m.peak);
  });
}
function showTest() {
  const f = frames.at(-1);
  const [number, name] = f.part, test = tour.job.tests[number];
  window.tellTest(`${tour.job.name}: ${test.number}`);
  $('miniLabel').textContent = `${tour.job.name}, ${test.name}`;
  $('miniPurpose').textContent = test.purpose ?? '';
  $('miniNow').textContent = name;
  const touch = f.touches[0]; if (touch) window.touched = [performance.now(), `Collision: ${LEG_NAMES[touch[0]]} ${touch[1]} and ${touch[2] < 0 ? 'body' : LEG_NAMES[touch[2]] + ' ' + touch[3]}`];
  $('miniTouch').textContent = window.touched && performance.now() - touched[0] < 1500 ? touched[1] : '';
  drawBars();
  if (Math.hypot(f.pose.x - way.at(-1).x, f.pose.y - way.at(-1).y) > 2) { way.push(new THREE.Vector3(f.pose.x, f.pose.y, 0.6)); if (way.length > 200) way.shift(); path.geometry.dispose(); path.geometry = new THREE.BufferGeometry().setFromPoints(way); }
}

// ================ draw loop ================
let size = '', lastText = 0, drawn = [];
function loop(t) {
  requestAnimationFrame(loop);
  drawn.push(t); if (WATCH && t - drawn[0] > 2000) { // tell the split screen how smoothly this view runs
    const worst = Math.max(...drawn.slice(1).map((v, i) => v - drawn[i]));
    parent.postMessage({ fps: (drawn.length - 1) / (t - drawn[0]) * 1000, worst, sums: window.sums, painting: window.painting, whole: window.whole, late: window.late ?? 0 }, `http://localhost:${location.port}`); drawn = [t]; window.late = 0;
  }
  const loopBegan = performance.now(); readPad();
  if (tour) advanceTour(t); else if (player) advancePlayer(t);
  const now = `${view.clientWidth}x${view.clientHeight}`;
  if (now !== size) {
    size = now; gl.setPixelRatio(Math.min(devicePixelRatio, 2)); gl.setSize(view.clientWidth, view.clientHeight);
    camera.aspect = view.clientWidth / view.clientHeight; camera.updateProjectionMatrix(); dirty = true;
  }
  if (!dirty) return;
  dirty = false;
  if (bot && frames.length) {
    const index = cursor ?? frames.length - 1, f = frames[index];
    pose(f, index);
    if (!WATCH && (t - lastText > 100 || paused)) { // a split screen tile does not show these // text and charts at 10 Hz are easier to read, and cheaper
      lastText = t; readouts(f); drawCharts(index);
      $('clock').textContent = `${(f.ms / 1000).toFixed(3)} s, tick ${f.n}`;
    }
    $('live').classList.toggle('on', cursor === null);
  }
  const drawing = performance.now(); orbit.update(); gl.render(scene, camera); window.painting = (window.painting ?? 0) * 0.95 + (performance.now() - drawing) * 0.05; window.whole = (window.whole ?? 0) * 0.95 + (performance.now() - loopBegan) * 0.05;
}
requestAnimationFrame(loop);

if (location.search === '?watch') location.replace('watch.html'); // the address of the old small window
if (WATCH) tile();

// For poking around from the browser console.
window.numa = { get frames() { return frames; }, get model() { return model; }, get peaks() { return peaks; } };

// For experiments from the browser console: await sim.runRoute('some-commit', 0) returns one analysed
// run, with every tick in .frames and the table's numbers in .values.
window.sim = { config: () => ({ settings: loadSettings(), speeds: servoSpeeds() }), footing, kneeBend, runRoute, MEASURES, METRICS, level, part, steps, summary, fetchRoute, analyseRoute, benchmark, directions };

/**
 * Every step in one part of the route: how far (cm), seen from the body, the foot was set down from
 * where it was picked up. Taken from what the planner asks for.
 */
function steps(run, k) {
  const list = [], ground = Array(6).fill(null), lifted = Array(6).fill(0); // last spot on the ground, moment of lifting
  for (const f of part(run, k)) f.feet.forEach(({ p }, i) => {
    if (p[2] > 0.01) { lifted[i] ||= f.ms; return; }
    if (lifted[i] && ground[i]) list.push({ leg: i, ms: lifted[i], length: Math.hypot(p[0] - ground[i][0], p[1] - ground[i][1]) });
    lifted[i] = 0; ground[i] = p;
  });
  return list.sort((a, b) => a.ms - b.ms);
}

/** Full travel of a leg servo in degrees, from its datasheet and calibration.js. */
const span = (leg, joint) => { const [b, c] = model.legs[leg].servo[joint]; return model.servos[b][c].span; };

/** The highest servo torque of each joint type (kg·cm) and the mean power (W) in every 0.2 s of a run. */
function trace(run) {
  const out = { secs: 0.2, start: run.frames[0].ms / 1000, torque: [[], [], []], watts: [] };
  let bin = [], end = run.frames[0].ms + 200;
  const flush = () => {
    JOINTS.forEach((_, k) => out.torque[k].push(+(Math.max(0, ...bin.map(f => Math.max(...f.servoTorque.map(row => row[k])))) / KGCM).toFixed(1)));
    out.watts.push(+(bin.reduce((a, f) => a + f.power, 0) / (bin.length || 1)).toFixed(1));
  };
  for (const f of run.frames) { if (f.ms >= end) { flush(); bin = []; end += 200; } bin.push(f); }
  if (bin.length) flush();
  return out;
}

/** The numbers the dashboard keeps of one run. Torque is on the servo's side of the gears, in kg·cm. */
function summary(run) {
  const total = run.peaks.secs, of = (k, value) => level(run.frames, (f, i) => value(f, i, k));
  return {
    values: Object.fromEntries(MEASURES.map((m, i) => [m[0], +run.values[i].toFixed(3)])),
    joints: JOINTS.map((name, k) => ({
      name, watts: run.peaks.jointJoules[k] / total, torque: of(k, (f, i, k) => f.servoTorque[i][k]) / KGCM, peak: run.peaks.servoTorque[k] / KGCM,
      stall: settings.stall[k] / KGCM, fine: settings.stall[k] * settings.fine[k] / KGCM, pulses: crossingsOf(run, k),
      speed: run.peaks.servoRate[k], maxSpeed: speeds[k],
      // How much of the servo's travel the route uses, and the share of time a joint is stopped by its end
      travel: 200 * of(k, (f, i, k) => Math.abs(f.goal[i][k]) / span(i, k)),
      atEnd: 100 * run.frames.reduce((a, f) => a + f.atLimit.filter(row => row[k]).length, 0) / run.frames.length / 6,
      legs: LEG_NAMES.map((_, i) => { const v = run.frames.map(f => f.servoTorque[i][k]).sort((a, b) => a - b); return v[Math.floor(v.length * 0.99)] / KGCM; }),
    })),
    trace: trace(run),
    parts: run.sections.map((s, k) => {
      const list = part(run, k), st = steps(run, k), mean = a => a.reduce((x, y) => x + y.length, 0) / (a.length || 1), third = Math.ceil(st.length / 3);
      const secs = (list.at(-1).ms - list[0].ms) / 1000;
      return { name: s.name, secs, watts: list.reduce((a, f) => a + f.power, 0) / list.length, jolt: level(list, METRICS.jolt[2]),
               turn: (list.at(-1).pose.yaw - list[0].pose.yaw) * 180 / Math.PI, cm: Math.hypot(list.at(-1).pose.x - list[0].pose.x, list.at(-1).pose.y - list[0].pose.y),
               steps: st.length, firstSteps: mean(st.slice(0, third)), lastSteps: mean(st.slice(-third)),
               lift: level(list, (f, i) => f.stall[i][1]) * 100, knee: level(list, (f, i) => f.stall[i][2]) * 100, pulses: run.peaks.crossings.filter(c => c.pulse.from >= list[0].ms && c.pulse.from <= list.at(-1).ms).length };
    }),
  };
}
