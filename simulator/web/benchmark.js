// Runs the benchmark (sim/benchmark.txt, 81 runs a version) over all conditions, from the browser console.
// For the occasional full check (sim/benchmark-full.txt, 108 runs) first call useFull().
//   const { start } = await import('/benchmark.js'); start([['main', 'main', 'Original'], ['new', '', 'New code']]);
// Each version is [short name, commit or '' for the working files, name to show]. Results collect in
// localStorage, so after a reload the same call goes on where it stopped. A browser tab runs out of
// memory after about a hundred runs, so it stops after `batch` runs: reload the page and call again.
export const HEIGHTS = [12.2, 15.2, 18.2], STANCES = [28, 32, 36], GAITS = ['3 legs', '2 legs', '1 leg'];
export const LOOKS = [['Ahead', {}], ['To the side', { lookx: 1 }], ['Up', { looky: 1 }], ['Side to side', { look: 1 }]];
// The standard benchmark leaves out the last look: it is a mix of the first two
let route = 'benchmark', looks = LOOKS.slice(0, 3);
export let DIRECTIONS = ['Forward', 'Left', 'Diagonal'];
export function useFull() { route = 'benchmark-full'; looks = LOOKS; DIRECTIONS = ['Forward', 'Right', 'Backward', 'Left']; }

export const state = { left: 0, busy: 0, errors: [] };
export const rows = () => JSON.parse(localStorage.getItem(route) || '[]');

export function start(versions, batch = 60, workers = 3) {
  const have = new Set(rows().map(r => r.slice(0, 5).join())), jobs = [];
  GAITS.forEach((gait, g) => HEIGHTS.forEach((height, h) => STANCES.forEach((stance, s) => looks.forEach(([look, stick], l) => versions.forEach(([id, ref, name]) => {
    if (!have.has([id, g, h, s, l].join())) jobs.push({ key: [id, g, h, s, l], options: { route, ref, cycle: g, height: h, stance: s - 1, ...stick,
      label: `${name}, ${gait} at a time, height ${height} cm, stance ${stance} cm, look ${look.toLowerCase()}` } });
  })))));
  state.left = jobs.length;
  const now = jobs.splice(0, batch);
  const work = async () => {
    state.busy++;
    for (let job; (job = now.shift());) {
      try {
        const found = window.sim.benchmark(await window.sim.fetchRoute(job.options)).map(d => [...job.key, DIRECTIONS.indexOf(d.name),
          ...[...d.load, ...d.pulses, d.watts, d.perMetre, d.cm, d.jolt, d.drift].map(v => +v.toPrecision(3))]);
        localStorage.setItem(route, JSON.stringify([...rows(), ...found])); state.left--;
      } catch (e) { state.errors.push(`${job.options.label}: ${e}`); }
    }
    state.busy--;
  };
  for (let i = 0; i < workers; i++) work();
}
