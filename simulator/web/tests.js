// The 16 standard tests. Used by the split screen (watch.html), which shows them four at a time in this
// order, and by the dashboard's benchmark.
export const GAITS = ['3 legs', '2 legs', '1 leg'];
/** Body height and stance in cm, and where the robot looks. */
export const CONDITIONS = [ // all three heights allow the full tilt with six feet carrying weight
  [18.2, 32, 'ahead'], [21.2, 32, 'ahead'], [24.2, 32, 'ahead'], [18.2, 36, 'ahead'],
  [18.2, 32, 'up'], [18.2, 32, 'to the side'], [21.2, 32, 'up'], [24.2, 32, 'up'],
];
const STANCES = { 28: 'narrow', 32: 'normal', 36: 'wide' };
const STICK = { ahead: {}, 'to the side': { lookx: 1 }, up: { looky: 1 } };

// Walk forward, left and diagonally over small bumps (sim/benchmark.txt). `cycle` is a place in GAITS,
// `condition` one in CONDITIONS. `options` is what the server needs to run it, see route_script in run.py.
const walk = (cycle, condition) => {
  const [height, stance, look] = CONDITIONS[condition];
  return { cycle, condition, name: `${GAITS[cycle]} at a time, ${height} cm high, ${STANCES[stance]} stance, look ${look}`,
    options: { route: 'benchmark', cycle, height: Math.round((height - 12.2) / 3), stance: (stance - 32) / 4, ...STICK[look] } };
};
// The long route with turns and abrupt stops (sim/route.txt).
const route = cycle => ({ cycle, name: `${GAITS[cycle]} at a time, route with turns and stops`, options: { route: 'route', cycle, height: 2 } });

// What each test is for, in the order of TESTS and TURNS. Shown in the split screen and on the dashboard.
export const PURPOSES = [
  "Standing height: the normal way to walk. Are knees and hips safe?",
  "Higher up: do longer legs spare the knees?",
  "Highest: how much reach is left?",
  "Wide stance: is there more room between the legs?",
  "Looking up at full tilt: do all legs share the load?",
  "Looking sideways: does twisting the body while walking strain the hips?",
  "Looking up, higher: do the back knees get more room?",
  "Stops and turns: how big are the jolts when the stick moves suddenly?",
  "Two legs at a time: does lifting fewer legs lower the load?",
  "Two legs at a time, higher: does it stay steady?",
  "Two legs at a time, looking up: can the other four legs hold a tilted body?",
  "Two legs at a time, stops and turns: does it stay smooth?",
  "One leg at a time: is the calmest walk also the lightest?",
  "One leg at a time, higher: does it stay steady?",
  "One leg at a time, looking up: how much do five legs share the load?",
  "One leg at a time, stops and turns: do the feet keep up without slipping?",
  "Turning, three legs at a time: do the steps stay full size?",
  "Turning, two legs at a time: do the steps stay full size?",
  "Turning, one leg at a time: do the steps stay full size?",
  "Turning higher up: do long legs turn as smoothly?"
];

export const TESTS = [
  walk(0, 0), walk(0, 1), walk(0, 2), walk(0, 3),
  walk(0, 4), walk(0, 5), walk(0, 6), route(0),
  walk(1, 0), walk(1, 1), walk(1, 7), route(1),
  walk(2, 0), walk(2, 2), walk(2, 7), route(2),
].map((test, i) => ({ number: i + 1, purpose: PURPOSES[i], ...test }));

// The turning moves of sim/turning.txt. Four of them, so that they fill one set of the split screen.
export const TURNS = [[0, 2], [1, 2], [2, 2], [0, 3]].map(([cycle, height], i) => ({ number: 17 + i, purpose: PURPOSES[16 + i], options: { route: 'turning', cycle, height },
  name: `${GAITS[cycle]} at a time, turning${height > 2 ? ', body higher' : ''}` }));
