// Path planning for the Flight Deck's click-to-go and routes: A* on a grid
// over the geofence, around the obstacles the drone cannot fly over at its
// altitude, then shortened to straight lines wherever there is a clear line
// of sight. Pure functions, no DOM. Loaded as a plain <script> in the page
// and imported as CommonJS by the Vitest suite, like lib.js.
//
// Coordinates are local NED metres: {north, east}. Obstacles use the
// course's boxes: {name, north, east, sizeN, sizeE, h, roof: {h}}.

const PLANNER_DEFAULTS = {
  cell: 0.5,          // m, grid resolution
  clearance: 1.25,    // m kept between the airframe's centre and a wall
  overMargin: 1.0,    // m: an obstacle this far below the flight altitude is flown over
  fenceMargin: 0.5,   // m kept inside the geofence
};

function obstacleTop(ob) {
  return ob.h + ((ob.roof && ob.roof.h) || 0);
}

// The obstacles that block flight at `alt`, inflated by the clearance.
function blockingBoxes(obstacles, alt, o) {
  return (obstacles || [])
    .filter(ob => obstacleTop(ob) + o.overMargin > alt)
    .map(ob => ({
      name: ob.name,
      n0: ob.north - ob.sizeN / 2 - o.clearance, n1: ob.north + ob.sizeN / 2 + o.clearance,
      e0: ob.east - ob.sizeE / 2 - o.clearance, e1: ob.east + ob.sizeE / 2 + o.clearance,
    }));
}

function makeMap(opts) {
  const o = { ...PLANNER_DEFAULTS, ...opts };
  const f = o.fence || { nMin: -100, nMax: 100, eMin: -100, eMax: 100 };
  const nMin = f.nMin + o.fenceMargin, nMax = f.nMax - o.fenceMargin;
  const eMin = f.eMin + o.fenceMargin, eMax = f.eMax - o.fenceMargin;
  const boxes = blockingBoxes(o.obstacles, o.alt || 0, o);
  const rows = Math.max(1, Math.floor((nMax - nMin) / o.cell) + 1);
  const cols = Math.max(1, Math.floor((eMax - eMin) / o.cell) + 1);
  function freePoint(n, e, fenceOnly) {
    if (n < nMin - 1e-9 || n > nMax + 1e-9 || e < eMin - 1e-9 || e > eMax + 1e-9) return false;
    if (fenceOnly) return true;
    for (const b of boxes) if (n > b.n0 && n < b.n1 && e > b.e0 && e < b.e1) return false;
    return true;
  }
  // Rasterise: every cell inside the fence is free, then clear out each box.
  const free = new Uint8Array(rows * cols);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) free[r * cols + c] = freePoint(nMin + r * o.cell, eMin + c * o.cell, true) ? 1 : 0;
  }
  for (const b of boxes) {
    const r0 = Math.max(0, Math.floor((b.n0 - nMin) / o.cell)), r1 = Math.min(rows - 1, Math.ceil((b.n1 - nMin) / o.cell));
    const c0 = Math.max(0, Math.floor((b.e0 - eMin) / o.cell)), c1 = Math.min(cols - 1, Math.ceil((b.e1 - eMin) / o.cell));
    for (let r = r0; r <= r1; r++) {
      const n = nMin + r * o.cell;
      if (!(n > b.n0 && n < b.n1)) continue;
      for (let c = c0; c <= c1; c++) {
        const e = eMin + c * o.cell;
        if (e > b.e0 && e < b.e1) free[r * cols + c] = 0;
      }
    }
  }
  const toCell = (n, e) => [
    Math.min(rows - 1, Math.max(0, Math.round((n - nMin) / o.cell))),
    Math.min(cols - 1, Math.max(0, Math.round((e - eMin) / o.cell))),
  ];
  const toPoint = (r, c) => ({ north: nMin + r * o.cell, east: eMin + c * o.cell });
  // Grid lookup: much faster than testing every box, for line-of-sight checks.
  function freeAt(n, e) {
    if (n < nMin - o.cell / 2 || n > nMax + o.cell / 2 || e < eMin - o.cell / 2 || e > eMax + o.cell / 2) return false;
    const [r, c] = toCell(n, e);
    return free[r * cols + c] === 1;
  }
  return { o, rows, cols, free, freePoint, freeAt, toCell, toPoint, boxes };
}

// True when the straight segment a-b stays in free space. A start that is
// already inside the clearance (hovering close to a wall) may leave it: only
// re-entering blocked space counts.
function clearLine(map, a, b) {
  const len = Math.hypot(b.north - a.north, b.east - a.east);
  const steps = Math.max(1, Math.ceil(len / 0.2));
  let leaving = !map.freeAt(a.north, a.east);
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const ok = map.freeAt(a.north + (b.north - a.north) * t, a.east + (b.east - a.east) * t);
    if (leaving) {
      if (ok) { leaving = false; continue; }
      if (t * len > map.o.clearance + 0.25) return false;   // that is through the wall, not away from it
      continue;
    }
    if (!ok) return false;
  }
  return !leaving;
}

// The nearest free grid cell to (r, c), searching outwards ring by ring.
function nearestFree(map, r, c) {
  if (map.free[r * map.cols + c]) return [r, c];
  const maxRing = Math.max(map.rows, map.cols);
  for (let k = 1; k < maxRing; k++) {
    let best = null, bestD = Infinity;
    for (let dr = -k; dr <= k; dr++) {
      for (let dc = -k; dc <= k; dc++) {
        if (Math.max(Math.abs(dr), Math.abs(dc)) !== k) continue;
        const rr = r + dr, cc = c + dc;
        if (rr < 0 || cc < 0 || rr >= map.rows || cc >= map.cols || !map.free[rr * map.cols + cc]) continue;
        const d = dr * dr + dc * dc;
        if (d < bestD) { bestD = d; best = [rr, cc]; }
      }
    }
    if (best) return best;
  }
  return null;
}

// Minimal binary heap on [priority, value].
function heapPush(h, item) {
  h.push(item);
  let i = h.length - 1;
  while (i > 0) {
    const p = (i - 1) >> 1;
    if (h[p][0] <= h[i][0]) break;
    [h[p], h[i]] = [h[i], h[p]];
    i = p;
  }
}
function heapPop(h) {
  const top = h[0], last = h.pop();
  if (h.length) {
    h[0] = last;
    let i = 0;
    for (;;) {
      const l = 2 * i + 1, r = l + 1;
      let m = i;
      if (l < h.length && h[l][0] < h[m][0]) m = l;
      if (r < h.length && h[r][0] < h[m][0]) m = r;
      if (m === i) break;
      [h[m], h[i]] = [h[i], h[m]];
      i = m;
    }
  }
  return top;
}

// Plan from `start` to `goal` ({north, east}) at altitude `opts.alt`.
// Returns {points, length, goalMoved, goal} where points run from the first
// turn to the goal (the start is not included), or null if there is no way
// through at this altitude.
function planPath(start, goal, opts = {}) {
  const map = makeMap(opts);
  let goalPt = { north: goal.north, east: goal.east };
  let goalMoved = false;
  if (!map.freePoint(goalPt.north, goalPt.east)) {
    const [gr, gc] = map.toCell(goalPt.north, goalPt.east);
    const nf = nearestFree(map, gr, gc);
    if (!nf) return null;
    goalPt = map.toPoint(nf[0], nf[1]);
    goalMoved = true;
  }
  const startPt = { north: start.north, east: start.east };
  if (clearLine(map, startPt, goalPt)) {
    return { points: [goalPt], length: Math.hypot(goalPt.north - startPt.north, goalPt.east - startPt.east), goalMoved, goal: goalPt };
  }

  // A* over 8-connected cells. The start may sit inside an inflated box
  // (hovering close to a wall): begin from the nearest free cell.
  const [sr0, sc0] = map.toCell(startPt.north, startPt.east);
  const s = nearestFree(map, sr0, sc0);
  const [gr0, gc0] = map.toCell(goalPt.north, goalPt.east);
  const g = nearestFree(map, gr0, gc0);
  if (!s || !g) return null;
  const { rows, cols, free } = map;
  const sIdx = s[0] * cols + s[1], gIdx = g[0] * cols + g[1];
  const cost = new Float64Array(rows * cols).fill(Infinity);
  const from = new Int32Array(rows * cols).fill(-1);
  const closed = new Uint8Array(rows * cols);
  const h = (r, c) => {
    const dr = Math.abs(r - g[0]), dc = Math.abs(c - g[1]);
    return (dr + dc) + (Math.SQRT2 - 2) * Math.min(dr, dc);
  };
  cost[sIdx] = 0;
  const open = [[h(s[0], s[1]), sIdx]];
  const DIRS = [[1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1], [1, 1, Math.SQRT2], [1, -1, Math.SQRT2], [-1, 1, Math.SQRT2], [-1, -1, Math.SQRT2]];
  let found = false;
  while (open.length) {
    const [, idx] = heapPop(open);
    if (closed[idx]) continue;
    closed[idx] = 1;
    if (idx === gIdx) { found = true; break; }
    const r = Math.floor(idx / cols), c = idx % cols;
    for (const [dr, dc, w] of DIRS) {
      const rr = r + dr, cc = c + dc;
      if (rr < 0 || cc < 0 || rr >= rows || cc >= cols) continue;
      const j = rr * cols + cc;
      if (!free[j] || closed[j]) continue;
      // No cutting a corner diagonally between two blocked cells.
      if (dr && dc && (!free[r * cols + cc] || !free[rr * cols + c])) continue;
      const nc = cost[idx] + w;
      if (nc < cost[j]) {
        cost[j] = nc;
        from[j] = idx;
        heapPush(open, [nc + h(rr, cc), j]);
      }
    }
  }
  if (!found) return null;

  const cells = [];
  for (let i = gIdx; i !== -1; i = from[i]) cells.push(i);
  cells.reverse();
  const raw = cells.map(i => map.toPoint(Math.floor(i / cols), i % cols));
  raw[raw.length - 1] = goalPt;

  // Shorten: from each point, jump to the farthest one in plain sight.
  const points = [];
  let cur = startPt;
  let i = 0;
  while (i < raw.length) {
    let j = i;
    while (j + 1 < raw.length && clearLine(map, cur, raw[j + 1])) j++;
    points.push(raw[j]);
    cur = raw[j];
    i = j + 1;
  }
  let length = 0, prev = startPt;
  for (const p of points) { length += Math.hypot(p.north - prev.north, p.east - prev.east); prev = p; }
  return { points, length, goalMoved, goal: goalPt };
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { PLANNER_DEFAULTS, planPath, obstacleTop };
}
