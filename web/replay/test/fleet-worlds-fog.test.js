import { describe, it, expect } from 'vitest';
import { seededRandom, courseWorld, mazeWorld, forestWorld, makeWorld } from '../fleet-worlds.js';
import { createFog, reveal, revealAll, exploredFraction, knownWorld, segmentHitsBox } from '../fog.js';
import { planPath } from '../path-planner.js';
import { padLayout } from '../fleet.js';

const PADS = padLayout(6);
const clearOfPads = world => world.obstacles.every(ob =>
  PADS.every(p => Math.abs(ob.north - p.north) > ob.sizeN / 2 + 2 || Math.abs(ob.east - p.east) > ob.sizeE / 2 + 2));
const insideFence = (world, p) => p.north > world.fence.nMin && p.north < world.fence.nMax && p.east > world.fence.eMin && p.east < world.fence.eMax;

describe('worlds', () => {
  it('the same seed gives the same map, another seed a different one', () => {
    expect(mazeWorld(5)).toEqual(mazeWorld(5));
    expect(forestWorld(5)).toEqual(forestWorld(5));
    expect(mazeWorld(5).obstacles).not.toEqual(mazeWorld(6).obstacles);
    const r = seededRandom(9);
    const xs = Array.from({ length: 1000 }, r);
    expect(Math.min(...xs)).toBeGreaterThanOrEqual(0);
    expect(Math.max(...xs)).toBeLessThan(1);
  });

  it('every world keeps the launch pads clear and its obstacles inside the fence', () => {
    for (const w of [courseWorld(), mazeWorld(1), mazeWorld(42), forestWorld(1), forestWorld(42)]) {
      expect(clearOfPads(w), w.name).toBe(true);
      for (const ob of w.obstacles) expect(insideFence(w, ob), `${w.name} ${ob.name}`).toBe(true);
    }
    expect(makeWorld('nope').kind).toBe('course');
  });

  it('the maze has a way from the entrance to the exit, and walls drones cannot fly over', () => {
    for (const seed of [1, 2, 3, 99]) {
      const w = mazeWorld(seed);
      expect(w.obstacles.every(ob => ob.h > 4)).toBe(true);
      const r = planPath({ north: 0, east: w.entrance.east }, { north: w.exit.north + 3, east: w.exit.east },
        { obstacles: w.obstacles, fence: w.fence, alt: 2.5, clearance: w.clearance });
      expect(r, 'seed ' + seed).not.toBeNull();
      // A maze, not an open field: the way through is much longer than the straight line.
      expect(r.points.length).toBeGreaterThan(3);
      expect(r.length).toBeGreaterThan(Math.hypot(w.exit.north + 3, w.exit.east - w.entrance.east) + 5);
    }
  });

  it('the forest has trunks spaced so a drone fits between them, and a clearing', () => {
    const w = forestWorld(11);
    const trees = w.obstacles.filter(ob => ob.kind === 'tree');
    expect(trees.length).toBeGreaterThan(80);
    for (const t of trees) {
      expect(t.h).toBeGreaterThan(8);
      expect(Math.hypot(t.north - w.clearing.north, t.east - w.clearing.east)).toBeGreaterThan(w.clearing.r);
    }
    expect(w.obstacles.some(ob => ob.kind === 'log' && ob.h < 1.5)).toBe(true);
    const r = planPath({ north: 0, east: 0 }, { north: 74, east: 0 }, { obstacles: w.obstacles, fence: w.fence, alt: 2.5, clearance: w.clearance });
    expect(r).not.toBeNull();
  });
});

describe('fog of war', () => {
  const wall = { name: 'W', north: 10, east: 0, sizeN: 0.6, sizeE: 20, h: 6 };
  const behind = { name: 'B', north: 14, east: 0, sizeN: 1, sizeE: 1, h: 6 };
  const fence = { nMin: -5, nMax: 30, eMin: -15, eMax: 15 };

  it('segment and box tests agree with geometry', () => {
    expect(segmentHitsBox(0, 0, 20, 0, wall)).toBe(true);
    expect(segmentHitsBox(0, 12, 20, 12, wall)).toBe(false);
    expect(segmentHitsBox(0, 11, 20, 11, wall, 1.5)).toBe(true);
  });

  it('starts unknown and uncovers a circle around the sensor', () => {
    const fog = createFog(fence);
    expect(exploredFraction(fog)).toBe(0);
    const found = reveal(fog, { north: 0, east: 0, alt: 2.5 }, 6, []);
    expect(found).toEqual([]);
    const k = (n, e) => Math.floor((n - fence.nMin) / fog.cell) * fog.cols + Math.floor((e - fence.eMin) / fog.cell);
    expect(fog.seen[k(0, 0)]).toBe(1);
    expect(fog.seen[k(0, 5)]).toBe(1);
    expect(fog.seen[k(0, 8)]).toBe(0);
    expect(exploredFraction(fog)).toBeGreaterThan(0.05);
    expect(exploredFraction(fog)).toBeLessThan(0.15);
  });

  it('a wall hides what is behind it until the drone gets round it', () => {
    const obs = [wall, behind];
    const fog = createFog(fence);
    const k = (n, e) => Math.floor((n - fence.nMin) / fog.cell) * fog.cols + Math.floor((e - fence.eMin) / fog.cell);
    expect(reveal(fog, { north: 5, east: 0, alt: 2.5 }, 12, obs)).toEqual([0]);
    expect(fog.seen[k(13, 0)]).toBe(0);              // behind the wall: still dark
    expect(knownWorld({ obstacles: obs }, fog).obstacles).toEqual([wall]);
    expect(reveal(fog, { north: 14, east: 12, alt: 2.5 }, 13, obs, true)).toEqual([1]);
    expect(fog.seen[k(13, 0)]).toBe(1);
  });

  it('logs below the drone do not block its view', () => {
    const log = { name: 'L', north: 4, east: 0, sizeN: 0.6, sizeE: 6, h: 0.6 };
    const fog = createFog(fence);
    reveal(fog, { north: 0, east: 0, alt: 2.5 }, 10, [log, behind]);
    expect(fog.found.has(0)).toBe(true);
    expect(fog.found.has(1)).toBe(false);            // 14 m away: out of range, not hidden
    reveal(fog, { north: 5, east: 0, alt: 2.5 }, 10, [log, behind]);
    expect(fog.found.has(1)).toBe(true);
  });

  it('reveal all shows the whole map', () => {
    const fog = createFog(fence);
    revealAll(fog, [wall, behind]);
    expect(exploredFraction(fog)).toBe(1);
    expect(knownWorld({ obstacles: [wall, behind] }, fog).obstacles).toHaveLength(2);
  });
});
