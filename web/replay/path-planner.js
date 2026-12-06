// 2-D path planning for the fleet controller: A* on a grid around box
// obstacles, then line-of-sight smoothing into a few waypoints. Plans in
// north/east metres; obstacles are boxes {north, east, sizeN, sizeE}
// (lib.js COURSE_OBSTACLES) and the fence is {nMin, nMax, eMin, eMax}.
// Every obstacle is avoided at any height: the planner does not fly over
// roofs. Loaded as a plain <script>, and as CommonJS by the Vitest suite.

const PLANNER_DEFAULTS = {
  cell: 0.5,          // m grid resolution
  clearance: 2.0,     // m kept from every obstacle face (airframe radius 0.45 + margin)
  fenceMargin: 1.0,   // m kept inside the fence
  maxNodes: 200000,
};

function plannerBlocked(n, e, obstacles, clearance) {
  for (const ob of obstacles || []) {
    if (Math.abs(n - ob.north) < ob.sizeN / 2 + clearance && Math.abs(e - ob.east) < ob.sizeE / 2 + clearance) return true;
  }
  return false;
}

function insideFence(n, e, fence, margin) {
  if (!fence) return true;
  return n >= fence.nMin + margin && n <= fence.nMax - margin && e >= fence.eMin + margin && e <= fence.eMax - margin;
}

// True when the straight segment a->b keeps the clearance everywhere.
function segmentClear(a, b, world = {}, opts = {}) {
  const o = { ...PLANNER_DEFAULTS, ...opts };
  const len = Math.hypot(b.north - a.north, b.east - a.east);
  const steps = Math.max(1, Math.ceil(len / (o.cell / 2)));
  for (let i = 0; i <= steps; i++) {
    const t = i / steps;
    const n = a.north + (b.north - a.north) * t, e = a.east + (b.east - a.east) * t;
    if (plannerBlocked(n, e, world.obstacles, o.clearance)) return false;
    if (!insideFence(n, e, world.fence, o.fenceMargin)) return false;
  }
  return true;
}

// Plan from start to goal. Returns the waypoints to fly (start excluded,
// goal last), or null when no path exists. A goal inside an obstacle's
// clearance moves to the nearest free point.
function planPath(start, goal, world = {}, opts = {}) {
  const o = { ...PLANNER_DEFAULTS, ...opts };
  const fence = world.fence || {
    nMin: Math.min(start.north, goal.north) - 30, nMax: Math.max(start.north, goal.north) + 30,
    eMin: Math.min(start.east, goal.east) - 30, eMax: Math.max(start.east, goal.east) + 30,
  };
  const n0 = fence.nMin + o.fenceMargin, e0 = fence.eMin + o.fenceMargin;
  const rows = Math.floor((fence.nMax - o.fenceMargin - n0) / o.cell) + 1;
  const cols = Math.floor((fence.eMax - o.fenceMargin - e0) / o.cell) + 1;
  if (rows < 1 || cols < 1) return null;
  const clampI = (v, hi) => Math.max(0, Math.min(hi - 1, v));
  const toCell = p => [clampI(Math.round((p.north - n0) / o.cell), rows), clampI(Math.round((p.east - e0) / o.cell), cols)];
  const toPoint = (r, c) => ({ north: n0 + r * o.cell, east: e0 + c * o.cell });
  const free = new Uint8Array(rows * cols);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const p = toPoint(r, c);
      free[r * cols + c] = plannerBlocked(p.north, p.east, world.obstacles, o.clearance) ? 0 : 1;
    }
  }
  // Nearest free cell, searching outward ring by ring.
  function nearestFree(rc) {
    const [r0, c0] = rc;
    if (free[r0 * cols + c0]) return rc;
    for (let k = 1; k < Math.max(rows, cols); k++) {
      let best = null, bestD = Infinity;
      for (let r = r0 - k; r <= r0 + k; r++) {
        for (let c = c0 - k; c <= c0 + k; c++) {
          if (r < 0 || c < 0 || r >= rows || c >= cols) continue;
          if (Math.max(Math.abs(r - r0), Math.abs(c - c0)) !== k || !free[r * cols + c]) continue;
          const d = Math.hypot(r - r0, c - c0);
          if (d < bestD) { bestD = d; best = [r, c]; }
        }
      }
      if (best) return best;
    }
    return null;
  }
  const sCell = nearestFree(toCell(start));
  const gCell = nearestFree(toCell(goal));
  if (!sCell || !gCell) return null;
  const goalFree = free[toCell(goal)[0] * cols + toCell(goal)[1]] && insideFence(goal.north, goal.east, fence, o.fenceMargin);
  const finalGoal = goalFree ? { north: goal.north, east: goal.east } : toPoint(gCell[0], gCell[1]);

  if (segmentClear(start, finalGoal, { obstacles: world.obstacles, fence }, o)) return [finalGoal];

  // A*, 8-connected, octile heuristic, binary heap.
  const N = rows * cols;
  const g = new Float64Array(N).fill(Infinity);
  const parent = new Int32Array(N).fill(-1);
  const closed = new Uint8Array(N);
  const heap = [];
  const push = (f, i) => {
    heap.push([f, i]);
    let k = heap.length - 1;
    while (k > 0) {
      const p = (k - 1) >> 1;
      if (heap[p][0] <= heap[k][0]) break;
      [heap[p], heap[k]] = [heap[k], heap[p]];
      k = p;
    }
  };
  const pop = () => {
    const top = heap[0], last = heap.pop();
    if (heap.length) {
      heap[0] = last;
      let k = 0;
      for (;;) {
        const l = 2 * k + 1, r = l + 1;
        let m = k;
        if (l < heap.length && heap[l][0] < heap[m][0]) m = l;
        if (r < heap.length && heap[r][0] < heap[m][0]) m = r;
        if (m === k) break;
        [heap[m], heap[k]] = [heap[k], heap[m]];
        k = m;
      }
    }
    return top;
  };
  const h = (r, c) => {
    const dr = Math.abs(r - gCell[0]), dc = Math.abs(c - gCell[1]);
    return (dr + dc + (Math.SQRT2 - 2) * Math.min(dr, dc));
  };
  const si = sCell[0] * cols + sCell[1], gi = gCell[0] * cols + gCell[1];
  g[si] = 0;
  push(h(sCell[0], sCell[1]), si);
  let expanded = 0;
  while (heap.length) {
    const [, i] = pop();
    if (closed[i]) continue;
    closed[i] = 1;
    if (i === gi) break;
    if (++expanded > o.maxNodes) return null;
    const r = Math.floor(i / cols), c = i % cols;
    for (let dr = -1; dr <= 1; dr++) {
      for (let dc = -1; dc <= 1; dc++) {
        if (!dr && !dc) continue;
        const rr = r + dr, cc = c + dc;
        if (rr < 0 || cc < 0 || rr >= rows || cc >= cols) continue;
        const j = rr * cols + cc;
        if (!free[j] || closed[j]) continue;
        // No corner cutting past a blocked cell.
        if (dr && dc && (!free[r * cols + cc] || !free[rr * cols + c])) continue;
        const ng = g[i] + (dr && dc ? Math.SQRT2 : 1);
        if (ng < g[j]) { g[j] = ng; parent[j] = i; push(ng + h(rr, cc), j); }
      }
    }
  }
  if (!closed[gi]) return null;
  const cells = [];
  for (let i = gi; i !== -1; i = parent[i]) cells.push(i);
  cells.reverse();
  const raw = cells.map(i => toPoint(Math.floor(i / cols), i % cols));
  raw[raw.length - 1] = finalGoal;

  // Smooth: from each kept point, jump to the farthest point still in sight.
  const W = { obstacles: world.obstacles, fence };
  const out = [];
  let from = { north: start.north, east: start.east };
  let k = 0;
  while (k < raw.length - 1) {
    let j = raw.length - 1;
    while (j > k + 1 && !segmentClear(from, raw[j], W, o)) j--;
    out.push(raw[j]);
    from = raw[j];
    k = j;
  }
  if (!out.length) out.push(finalGoal);
  return out;
}

function pathLength(start, points) {
  let len = 0, p = start;
  for (const q of points) { len += Math.hypot(q.north - p.north, q.east - p.east); p = q; }
  return len;
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { PLANNER_DEFAULTS, planPath, segmentClear, pathLength };
}
