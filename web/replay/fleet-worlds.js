// Worlds for the fleet controller: the obstacle course, a maze and a
// forest. Each is {kind, name, seed, fence, obstacles, clearance, sensorRange}
// in local NED metres, with obstacles as boxes {name, north, east, sizeN,
// sizeE, h, color, kind} like lib.js COURSE_OBSTACLES, so the flight model,
// the path planner and the fog of war all read them the same way. The maze
// and the forest are generated from a seed, so one seed always gives the
// same map. The launch pads sit on north 0, east -10..10: every world keeps
// that strip clear. Pure functions, no DOM; loaded as a plain <script> and
// as CommonJS by the Vitest suite.
// (The Flight Deck has its own single-drone worlds in worlds.js.)

const WORLD_KINDS = ['course', 'maze', 'forest'];

// mulberry32: small, fast, good enough to lay out walls and trees.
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

function courseWorld() {
  const course = typeof COURSE_OBSTACLES !== 'undefined' ? COURSE_OBSTACLES : require('./lib.js').COURSE_OBSTACLES;
  return {
    kind: 'course', name: 'Obstacle course', seed: 0,
    fence: { nMin: -5, nMax: 55, eMin: -23, eMax: 17, altMax: 12 },
    obstacles: course.map(ob => ({ ...ob, kind: 'building' })),
    clearance: 2.0, sensorRange: 12,
  };
}

// A perfect maze (one way between any two cells) cut by a depth-first
// search, entered from the launch area in the south and left by a gap in
// the north wall. Walls are taller than the drones fly.
function mazeWorld(seed = 1, opts = {}) {
  const cols = opts.cols || 7, rows = opts.rows || 7;
  const cell = opts.cell || 8;         // m between wall centres
  const thick = 0.6, h = 6;
  const rand = seededRandom(seed);
  const n0 = 8;                         // south wall, clear of the pads
  const e0 = -cols * cell / 2;
  // walls[r][c] = {n: wall on the north side, e: wall on the east side}
  const walls = Array.from({ length: rows }, () => Array.from({ length: cols }, () => ({ n: true, e: true })));
  const seen = Array.from({ length: rows }, () => new Array(cols).fill(false));
  const start = [0, Math.floor(cols / 2)];
  const stack = [start];
  seen[start[0]][start[1]] = true;
  while (stack.length) {
    const [r, c] = stack[stack.length - 1];
    const next = [[r + 1, c], [r - 1, c], [r, c + 1], [r, c - 1]]
      .filter(([rr, cc]) => rr >= 0 && cc >= 0 && rr < rows && cc < cols && !seen[rr][cc]);
    if (!next.length) { stack.pop(); continue; }
    const [rr, cc] = next[Math.floor(rand() * next.length)];
    if (rr > r) walls[r][c].n = false;
    else if (rr < r) walls[rr][cc].n = false;
    else if (cc > c) walls[r][c].e = false;
    else walls[rr][cc].e = false;
    seen[rr][cc] = true;
    stack.push([rr, cc]);
  }
  const exitCol = Math.floor(rand() * cols);
  const obstacles = [];
  const color = [0.42, 0.46, 0.52];
  const wall = (name, north, east, sizeN, sizeE) => obstacles.push({ name, kind: 'wall', north, east, sizeN, sizeE, h, color });
  // South boundary, with the entrance in front of the pads.
  for (let c = 0; c < cols; c++) {
    if (c === start[1]) continue;
    wall(`S${c}`, n0, e0 + (c + 0.5) * cell, thick, cell + thick);
  }
  // West boundary.
  for (let r = 0; r < rows; r++) wall(`W${r}`, n0 + (r + 0.5) * cell, e0, cell + thick, thick);
  for (let r = 0; r < rows; r++) {
    for (let c = 0; c < cols; c++) {
      const north = n0 + (r + 1) * cell, east = e0 + (c + 1) * cell;
      const top = r === rows - 1;
      if (walls[r][c].n && !(top && c === exitCol)) wall(`N${r}.${c}`, north, e0 + (c + 0.5) * cell, thick, cell + thick);
      if (walls[r][c].e) wall(`E${r}.${c}`, n0 + (r + 0.5) * cell, east, cell + thick, thick);
    }
  }
  const half = cols * cell / 2;
  return {
    kind: 'maze', name: 'Maze', seed,
    fence: { nMin: -6, nMax: n0 + rows * cell + 8, eMin: -half - 0.3, eMax: half + 0.3, altMax: 12 },   // hugs the side walls: no way round the outside
    obstacles, clearance: 1.6, sensorRange: 9,
    entrance: { north: n0, east: e0 + (start[1] + 0.5) * cell },
    exit: { north: n0 + rows * cell, east: e0 + (exitCol + 0.5) * cell },
  };
}

// A forest: trunks scattered with a minimum spacing, the canopy above the
// flying height, a few fallen logs low enough to fly over, and one clearing.
function forestWorld(seed = 1, opts = {}) {
  const rand = seededRandom(seed);
  const fence = { nMin: -6, nMax: 78, eMin: -38, eMax: 38, altMax: 12 };
  const minGap = opts.minGap || 5.5;    // m between trunk centres
  const clearing = { north: 40 + (rand() - 0.5) * 16, east: (rand() - 0.5) * 30, r: 7 };
  const trees = [];
  const tries = opts.tries || 1600;
  for (let k = 0; k < tries; k++) {
    const north = 7 + rand() * (fence.nMax - 9);
    const east = fence.eMin + 2 + rand() * (fence.eMax - fence.eMin - 4);
    if (Math.hypot(north - clearing.north, east - clearing.east) < clearing.r) continue;
    if (trees.some(t => Math.hypot(t.north - north, t.east - east) < minGap)) continue;
    const trunk = 0.5 + rand() * 0.5;
    trees.push({
      name: 'T' + (trees.length + 1), kind: 'tree', north, east, sizeN: trunk, sizeE: trunk,
      h: 9 + rand() * 7, canopy: 2.2 + rand() * 1.6, color: [0.36, 0.25, 0.16],
    });
  }
  const logs = [];
  for (let k = 0; k < 6; k++) {
    const north = 10 + rand() * 60, east = fence.eMin + 6 + rand() * (fence.eMax - fence.eMin - 12);
    const along = rand() < 0.5;
    const log = { name: 'L' + (k + 1), kind: 'log', north, east, sizeN: along ? 4 : 0.6, sizeE: along ? 0.6 : 4, h: 0.6, color: [0.30, 0.20, 0.12] };
    if (trees.some(t => Math.abs(t.north - north) < log.sizeN / 2 + 1 && Math.abs(t.east - east) < log.sizeE / 2 + 1)) continue;
    logs.push(log);
  }
  return {
    kind: 'forest', name: 'Forest', seed, fence,
    obstacles: trees.concat(logs), clearance: 1.3, sensorRange: 10, clearing,
  };
}

function makeWorld(kind, seed) {
  if (kind === 'maze') return mazeWorld(seed);
  if (kind === 'forest') return forestWorld(seed);
  return courseWorld();
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { WORLD_KINDS, seededRandom, courseWorld, mazeWorld, forestWorld, makeWorld };
}
