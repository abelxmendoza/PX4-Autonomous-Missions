import { describe, it, expect } from 'vitest';
import { makeMaze, makeForest, seededRandom, MAZE } from '../worlds.js';
import { createExploration, reveal, knownObstacles, exploredFraction, isSeen, FOG } from '../explore.js';
import { planPath } from '../path-planner.js';

const FENCE = { nMin: -5, nMax: 55, eMin: -23, eMax: 17, altMax: 12 };
const PAD = { north: 0, east: 0 };

function inside(ob, p, margin = 0) {
  return Math.abs(p.north - ob.north) < ob.sizeN / 2 + margin && Math.abs(p.east - ob.east) < ob.sizeE / 2 + margin;
}

describe('generated worlds', () => {
  it('the same seed gives the same world, another seed a different one', () => {
    expect(makeMaze(7, FENCE, PAD)).toEqual(makeMaze(7, FENCE, PAD));
    expect(makeMaze(7, FENCE, PAD).obstacles).not.toEqual(makeMaze(8, FENCE, PAD).obstacles);
    const r = seededRandom(1);
    const a = [r(), r(), r()];
    expect(a.every(v => v >= 0 && v < 1)).toBe(true);
  });

  for (const seed of [1, 2, 3, 42]) {
    it(`maze ${seed}: walls stay off the pad, and there is a way from the pad to the exit at flying height`, () => {
      const m = makeMaze(seed, FENCE, PAD);
      expect(m.obstacles.length).toBeGreaterThan(50);
      expect(m.obstacles.some(ob => inside(ob, PAD, 0.5))).toBe(false);
      for (const ob of m.obstacles) {
        expect(ob.north - ob.sizeN / 2).toBeGreaterThanOrEqual(FENCE.nMin);
        expect(ob.east + ob.sizeE / 2).toBeLessThanOrEqual(FENCE.eMax);
      }
      // The walls are taller than the maze's ceiling: no flying over them.
      expect(MAZE.height).toBeGreaterThan(m.altMax);
      const path = planPath(PAD, m.exit, { fence: FENCE, obstacles: m.obstacles, alt: 2.5 });
      expect(path).not.toBe(null);
      expect(path.goalMoved).toBe(false);
      // A maze makes you work for it: much longer than the straight line.
      expect(path.length).toBeGreaterThan(1.5 * Math.hypot(m.exit.north, m.exit.east));
    });
  }

  it('forest: trees keep the pad clear and apart, and the far end can be reached', () => {
    const f = makeForest(5, FENCE, PAD);
    expect(f.obstacles.length).toBeGreaterThan(40);
    expect(f.obstacles.every(t => Math.hypot(t.north, t.east) >= 5)).toBe(true);
    for (let i = 0; i < f.obstacles.length; i++) {
      for (let j = i + 1; j < f.obstacles.length; j++) {
        const a = f.obstacles[i], b = f.obstacles[j];
        expect(Math.hypot(a.north - b.north, a.east - b.east)).toBeGreaterThanOrEqual(5.5);
      }
    }
    expect(planPath(PAD, { north: 52, east: 0 }, { fence: FENCE, obstacles: f.obstacles, alt: 2.5 })).not.toBe(null);
  });
});

describe('fog of war', () => {
  const WALL = { name: 'W', north: 5, east: 0, sizeN: 0.4, sizeE: 10, h: 4 };

  it('starts unknown and uncovers a ring around the drone', () => {
    const x = createExploration(FENCE, []);
    expect(exploredFraction(x)).toBe(0);
    reveal(x, { north: 0, east: 0, alt: 2.5 });
    expect(isSeen(x, 0, 10)).toBe(true);
    expect(isSeen(x, 0, -11)).toBe(true);
    expect(isSeen(x, 30, 0)).toBe(false);
    expect(exploredFraction(x)).toBeGreaterThan(0.1);
    expect(exploredFraction(x)).toBeLessThan(0.3);
  });

  it('a wall taller than the drone hides what is behind it, and is itself discovered', () => {
    const x = createExploration(FENCE, [WALL]);
    const fresh = reveal(x, { north: 0, east: 0, alt: 2.5 });
    expect(fresh).toEqual([0]);
    expect(knownObstacles(x)).toEqual([WALL]);
    expect(isSeen(x, 8, 0)).toBe(false);     // behind the wall
    expect(isSeen(x, 3, 0)).toBe(true);      // in front of it
    // Climb above it and the view opens up.
    reveal(x, { north: 0, east: 0, alt: 6 });
    expect(isSeen(x, 8, 0)).toBe(true);
  });

  it('cells in view are VISIBLE; once the drone moves on they stay explored', () => {
    const x = createExploration(FENCE, []);
    reveal(x, { north: 0, east: 0, alt: 2.5 });
    const idx = r => Math.floor((r.north - FENCE.nMin) / 0.5) * x.cols + Math.floor((r.east - FENCE.eMin) / 0.5);
    expect(x.state[idx({ north: 0, east: 5 })]).toBe(FOG.VISIBLE);
    reveal(x, { north: 40, east: 0, alt: 2.5 });
    expect(x.state[idx({ north: 0, east: 5 })]).toBe(FOG.SEEN);
  });

  it('unknown obstacles are not known to the planner until seen', () => {
    const x = createExploration(FENCE, [WALL]);
    expect(knownObstacles(x)).toEqual([]);
    const blind = planPath(PAD, { north: 10, east: 0 }, { fence: FENCE, obstacles: knownObstacles(x), alt: 2.5 });
    expect(blind.points).toHaveLength(1);    // straight through: it does not know
    reveal(x, { north: 0, east: 0, alt: 2.5 });
    const seen = planPath(PAD, { north: 10, east: 0 }, { fence: FENCE, obstacles: knownObstacles(x), alt: 2.5 });
    expect(seen.points.length).toBeGreaterThan(1);   // now it goes around
  });
});
