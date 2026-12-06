// Generated worlds for the Flight Deck's manual flight: a maze and a forest,
// laid out inside the geofence from a seed, so the same seed always gives
// the same world. Pure functions, no DOM. Loaded as a plain <script> in the
// page and imported as CommonJS by the Vitest suite, like lib.js.
//
// Obstacles use the course's box format {name, north, east, sizeN, sizeE, h}
// so the flight model's collisions and the path planner work unchanged.
// Trees add {kind: 'tree', trunk, canopy} for drawing.

// Small, fast, seedable PRNG (mulberry32).
function seededRandom(seed) {
  let a = (seed >>> 0) || 1;
  return () => {
    a = (a + 0x6D2B79F5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
}

const MAZE = { cell: 5, wall: 0.4, height: 4, altMax: 3.5 };

// A perfect maze (one way between any two cells) by depth-first search,
// covering the fence. The launch pad sits in the start cell; the exit is the
// cell farthest from it along the maze.
function makeMaze(seed, fence, pad = { north: 0, east: 0 }) {
  const rnd = seededRandom(seed);
  const { cell, wall, height } = MAZE;
  // Line the grid up so the pad is in the middle of a cell, inside the fence.
  const m = 0.5;
  const n0 = pad.north - cell / 2 - Math.floor((pad.north - cell / 2 - fence.nMin - m) / cell) * cell;
  const e0 = pad.east - cell / 2 - Math.floor((pad.east - cell / 2 - fence.eMin - m) / cell) * cell;
  const rows = Math.floor((fence.nMax - m - n0) / cell);
  const cols = Math.floor((fence.eMax - m - e0) / cell);
  const cellOf = (n, e) => [
    Math.min(rows - 1, Math.max(0, Math.floor((n - n0) / cell))),
    Math.min(cols - 1, Math.max(0, Math.floor((e - e0) / cell))),
  ];
  // walls[r][c] = {north, east}: the walls on the north and east sides of a cell.
  const walls = Array.from({ length: rows }, () => Array.from({ length: cols }, () => ({ north: true, east: true })));
  const seen = Array.from({ length: rows }, () => new Array(cols).fill(false));
  const [sr, sc] = cellOf(pad.north, pad.east);
  const stack = [[sr, sc]];
  seen[sr][sc] = true;
  const depth = Array.from({ length: rows }, () => new Array(cols).fill(0));
  while (stack.length) {
    const [r, c] = stack[stack.length - 1];
    const next = [[r + 1, c], [r - 1, c], [r, c + 1], [r, c - 1]]
      .filter(([rr, cc]) => rr >= 0 && cc >= 0 && rr < rows && cc < cols && !seen[rr][cc]);
    if (!next.length) { stack.pop(); continue; }
    const [rr, cc] = next[Math.floor(rnd() * next.length)];
    if (rr === r + 1) walls[r][c].north = false;
    if (rr === r - 1) walls[rr][cc].north = false;
    if (cc === c + 1) walls[r][c].east = false;
    if (cc === c - 1) walls[rr][cc].east = false;
    seen[rr][cc] = true;
    depth[rr][cc] = depth[r][c] + 1;
    stack.push([rr, cc]);
  }
  let exit = [sr, sc];
  for (let r = 0; r < rows; r++) for (let c = 0; c < cols; c++) if (depth[r][c] > depth[exit[0]][exit[1]]) exit = [r, c];

  const obstacles = [];
  const add = (north, east, sizeN, sizeE) => obstacles.push({
    name: `W${obstacles.length + 1}`, kind: 'wall', north, east, sizeN, sizeE, h: height,
  });
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const n = n0 + r * cell, e = e0 + c * cell;
      if (walls[r][c].north) add(n + cell, e + cell / 2, wall, cell + wall);
      if (walls[r][c].east) add(n + cell / 2, e + cell, cell + wall, wall);
      if (r === 0) add(n, e + cell / 2, wall, cell + wall);
      if (c === 0) add(n + cell / 2, e, cell + wall, wall);
    }
  }
  return {
    kind: 'maze', seed, obstacles, altMax: MAZE.altMax,
    exit: { north: n0 + (exit[0] + 0.5) * cell, east: e0 + (exit[1] + 0.5) * cell },
    grid: { rows, cols, cell, n0, e0 },
  };
}

const FOREST = { count: 60, spacing: 5.5, padClear: 5, altMax: 12 };

// Trees scattered with a minimum spacing (dart throwing), none on the pad.
// Heights vary, so a pilot can climb over the short ones.
function makeForest(seed, fence, pad = { north: 0, east: 0 }) {
  const rnd = seededRandom(seed);
  const obstacles = [];
  const m = 1.5;
  for (let tries = 0; obstacles.length < FOREST.count && tries < FOREST.count * 60; tries++) {
    const north = fence.nMin + m + rnd() * (fence.nMax - fence.nMin - 2 * m);
    const east = fence.eMin + m + rnd() * (fence.eMax - fence.eMin - 2 * m);
    if (Math.hypot(north - pad.north, east - pad.east) < FOREST.padClear) continue;
    if (obstacles.some(t => Math.hypot(t.north - north, t.east - east) < FOREST.spacing)) continue;
    const h = 5 + rnd() * 8;                 // 5 to 13 m
    const canopy = 0.9 + rnd() * 0.8;        // canopy radius, m
    obstacles.push({
      name: `T${obstacles.length + 1}`, kind: 'tree', north, east,
      sizeN: canopy * 1.2, sizeE: canopy * 1.2, h,
      trunk: 0.18 + rnd() * 0.12, canopy,
    });
  }
  return { kind: 'forest', seed, obstacles, altMax: FOREST.altMax };
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { seededRandom, makeMaze, makeForest, MAZE, FOREST };
}
