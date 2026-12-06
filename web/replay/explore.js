// Fog of war for the Flight Deck: the map starts unknown and the drone
// uncovers it with a ring of sensor rays (think a 2-D lidar). A ray stops at
// the first obstacle taller than the drone, so walls hide what is behind
// them; from above a canopy the drone sees over it. Pure functions, no DOM.
// Loaded as a plain <script> in the page and imported as CommonJS by the
// Vitest suite.
//
// Each grid cell is UNSEEN, SEEN (explored, not in view now) or VISIBLE.

const FOG = { UNSEEN: 0, SEEN: 1, VISIBLE: 2 };
const EXPLORE_DEFAULTS = { cell: 0.5, range: 12, rays: 180 };

function createExploration(fence, obstacles, opts = {}) {
  const o = { ...EXPLORE_DEFAULTS, ...opts };
  const rows = Math.ceil((fence.nMax - fence.nMin) / o.cell);
  const cols = Math.ceil((fence.eMax - fence.eMin) / o.cell);
  // Which obstacle covers each cell (index + 1), for quick ray tests.
  const occ = new Int32Array(rows * cols);
  obstacles.forEach((ob, i) => {
    const r0 = Math.max(0, Math.floor((ob.north - ob.sizeN / 2 - fence.nMin) / o.cell));
    const r1 = Math.min(rows - 1, Math.floor((ob.north + ob.sizeN / 2 - fence.nMin) / o.cell));
    const c0 = Math.max(0, Math.floor((ob.east - ob.sizeE / 2 - fence.eMin) / o.cell));
    const c1 = Math.min(cols - 1, Math.floor((ob.east + ob.sizeE / 2 - fence.eMin) / o.cell));
    for (let r = r0; r <= r1; r++) for (let c = c0; c <= c1; c++) occ[r * cols + c] = i + 1;
  });
  return {
    o, fence, obstacles, rows, cols, occ,
    state: new Uint8Array(rows * cols),
    found: new Uint8Array(obstacles.length),   // 1 once an obstacle has been seen
    seenCount: 0,
  };
}

// Sweep the sensor from `pos` ({north, east, alt}). Returns the indices of
// obstacles seen for the first time.
function reveal(x, pos) {
  const { o, fence, rows, cols, occ, state, found, obstacles } = x;
  for (let i = 0; i < state.length; i++) if (state[i] === FOG.VISIBLE) state[i] = FOG.SEEN;
  const fresh = [];
  const step = o.cell * 0.7;
  const top = ob => ob.h + ((ob.roof && ob.roof.h) || 0);
  for (let k = 0; k < o.rays; k++) {
    const a = (k / o.rays) * Math.PI * 2;
    const dn = Math.cos(a), de = Math.sin(a);
    for (let d = 0; d <= o.range; d += step) {
      const r = Math.floor((pos.north + dn * d - fence.nMin) / o.cell);
      const c = Math.floor((pos.east + de * d - fence.eMin) / o.cell);
      if (r < 0 || c < 0 || r >= rows || c >= cols) break;
      const idx = r * cols + c;
      if (state[idx] === FOG.UNSEEN) x.seenCount++;
      state[idx] = FOG.VISIBLE;
      const ob = occ[idx];
      if (ob) {
        if (!found[ob - 1]) { found[ob - 1] = 1; fresh.push(ob - 1); }
        if (top(obstacles[ob - 1]) > pos.alt) break;   // it blocks the view
      }
    }
  }
  return fresh;
}

function knownObstacles(x) {
  return x.obstacles.filter((_, i) => x.found[i]);
}

function exploredFraction(x) {
  return x.seenCount / x.state.length;
}

function isSeen(x, north, east) {
  const r = Math.floor((north - x.fence.nMin) / x.o.cell);
  const c = Math.floor((east - x.fence.eMin) / x.o.cell);
  if (r < 0 || c < 0 || r >= x.rows || c >= x.cols) return false;
  return x.state[r * x.cols + c] !== FOG.UNSEEN;
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { FOG, EXPLORE_DEFAULTS, createExploration, reveal, knownObstacles, exploredFraction, isSeen };
}
