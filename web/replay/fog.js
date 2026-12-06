// Fog of war for the fleet controller. The map starts unknown; each drone's
// sensor uncovers the ground and the obstacles it can see within its range,
// and walls and trunks block its view, so a maze is learned corridor by
// corridor. Cells are 0 unknown, 1 explored; `visible` marks what some
// drone sees right now. Obstacles are found once and stay on the map.
// Planning uses only what has been found and treats the unknown as open,
// re-planning when a find blocks a route (the "free space assumption").
// Pure functions, no DOM; loaded as a plain <script> and as CommonJS.

const FOG_DEFAULTS = { cell: 1.0 };

function createFog(fence, opts = {}) {
  const cell = opts.cell || FOG_DEFAULTS.cell;
  const rows = Math.max(1, Math.ceil((fence.nMax - fence.nMin) / cell));
  const cols = Math.max(1, Math.ceil((fence.eMax - fence.eMin) / cell));
  return {
    cell, rows, cols, n0: fence.nMin, e0: fence.eMin,
    seen: new Uint8Array(rows * cols),
    visible: new Uint8Array(rows * cols),
    found: new Set(),        // indices into world.obstacles
    explored: 0,             // cells seen at least once
  };
}

// Does segment a-b cross box ob (2-D footprint)? Liang-Barsky clipping.
function segmentHitsBox(an, ae, bn, be, ob, grow = 0) {
  const n0 = ob.north - ob.sizeN / 2 - grow, n1 = ob.north + ob.sizeN / 2 + grow;
  const e0 = ob.east - ob.sizeE / 2 - grow, e1 = ob.east + ob.sizeE / 2 + grow;
  let t0 = 0, t1 = 1;
  const dn = bn - an, de = be - ae;
  const clip = (p, q) => {
    if (p === 0) return q >= 0;
    const r = q / p;
    if (p < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
    else { if (r < t0) return false; if (r < t1) t1 = r; }
    return true;
  };
  return clip(-dn, an - n0) && clip(dn, n1 - an) && clip(-de, ae - e0) && clip(de, e1 - ae) && t0 < t1;
}

// Obstacles tall enough to block the view from `alt` (a log does not).
function blocksView(ob, alt) {
  return ob.h + ((ob.roof && ob.roof.h) || 0) > alt;
}

// Uncover what a sensor at (north, east, alt) sees within `range`.
// `clearVisible` starts a new frame of "seen right now". Returns the
// indices of obstacles found by this call.
function reveal(fog, sensor, range, obstacles, clearVisible = false) {
  if (clearVisible) fog.visible.fill(0);
  const { north, east } = sensor;
  const alt = sensor.alt || 0;
  // Only obstacles near the sensor can block or be found.
  const near = [];
  (obstacles || []).forEach((ob, i) => {
    const dn = Math.max(0, Math.abs(ob.north - north) - ob.sizeN / 2);
    const de = Math.max(0, Math.abs(ob.east - east) - ob.sizeE / 2);
    if (Math.hypot(dn, de) <= range) near.push(i);
  });
  const blockers = near.filter(i => blocksView(obstacles[i], alt));
  const inside = i => {
    const ob = obstacles[i];
    return Math.abs(ob.north - north) < ob.sizeN / 2 && Math.abs(ob.east - east) < ob.sizeE / 2;
  };
  const sight = (tn, te, skip) => !blockers.some(i => i !== skip && !inside(i) && segmentHitsBox(north, east, tn, te, obstacles[i]));

  const { cell, rows, cols, n0, e0 } = fog;
  const r0 = Math.max(0, Math.floor((north - range - n0) / cell)), r1 = Math.min(rows - 1, Math.floor((north + range - n0) / cell));
  const c0 = Math.max(0, Math.floor((east - range - e0) / cell)), c1 = Math.min(cols - 1, Math.floor((east + range - e0) / cell));
  for (let r = r0; r <= r1; r++) {
    for (let c = c0; c <= c1; c++) {
      const cn = n0 + (r + 0.5) * cell, ce = e0 + (c + 0.5) * cell;
      if (Math.hypot(cn - north, ce - east) > range) continue;
      const k = r * cols + c;
      if (fog.visible[k] && fog.seen[k]) continue;
      if (!sight(cn, ce, -1)) continue;
      fog.visible[k] = 1;
      if (!fog.seen[k]) { fog.seen[k] = 1; fog.explored++; }
    }
  }
  const found = [];
  for (const i of near) {
    if (fog.found.has(i)) continue;
    const ob = obstacles[i];
    // The nearest point of its footprint, seen past every other obstacle.
    const pn = Math.max(ob.north - ob.sizeN / 2, Math.min(ob.north + ob.sizeN / 2, north));
    const pe = Math.max(ob.east - ob.sizeE / 2, Math.min(ob.east + ob.sizeE / 2, east));
    if (Math.hypot(pn - north, pe - east) > range) continue;
    if (!sight(pn, pe, i)) continue;
    fog.found.add(i);
    found.push(i);
  }
  return found;
}

function revealAll(fog, obstacles) {
  fog.seen.fill(1);
  fog.visible.fill(1);
  fog.explored = fog.rows * fog.cols;
  (obstacles || []).forEach((_, i) => fog.found.add(i));
}

function exploredFraction(fog) {
  return fog.explored / (fog.rows * fog.cols);
}

// The world as the fleet knows it: only the obstacles found so far.
function knownWorld(world, fog) {
  if (!fog) return world;
  return { ...world, obstacles: world.obstacles.filter((_, i) => fog.found.has(i)) };
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = { FOG_DEFAULTS, createFog, segmentHitsBox, reveal, revealAll, exploredFraction, knownWorld };
}
