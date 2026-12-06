import { describe, it, expect } from 'vitest';
import { planPath, segmentClear, pathLength, PLANNER_DEFAULTS } from '../path-planner.js';
import { COURSE_OBSTACLES } from '../lib.js';

const FENCE = { nMin: -5, nMax: 55, eMin: -23, eMax: 17, altMax: 12 };
const WORLD = { obstacles: COURSE_OBSTACLES, fence: FENCE };

function clearOfObstacles(start, pts, margin = PLANNER_DEFAULTS.clearance - 0.05) {
  let p = start;
  for (const q of pts) {
    if (!segmentClear(p, q, WORLD, { clearance: margin })) return false;
    p = q;
  }
  return true;
}

describe('path planner', () => {
  it('flies straight when nothing is in the way', () => {
    const path = planPath({ north: 0, east: 14 }, { north: 50, east: 14 }, WORLD);
    expect(path).toEqual([{ north: 50, east: 14 }]);
  });

  it('routes around OB5 instead of through it', () => {
    const start = { north: 30, east: 0 }, goal = { north: 46, east: 0 };
    expect(segmentClear(start, goal, WORLD)).toBe(false);
    const path = planPath(start, goal, WORLD);
    expect(path.length).toBeGreaterThan(1);
    expect(path.at(-1)).toEqual(goal);
    expect(clearOfObstacles(start, path)).toBe(true);
    // A detour, not a wander: under twice the straight line.
    expect(pathLength(start, path)).toBeLessThan(2 * 16);
  });

  it('crosses the whole course from the pads to the far end without touching anything', () => {
    const start = { north: 0, east: -4 }, goal = { north: 50, east: 0 };
    const path = planPath(start, goal, WORLD);
    expect(path).not.toBeNull();
    expect(clearOfObstacles(start, path)).toBe(true);
    for (const p of path) {
      expect(p.north).toBeGreaterThanOrEqual(FENCE.nMin);
      expect(p.east).toBeLessThanOrEqual(FENCE.eMax);
    }
  });

  it('moves a goal inside an obstacle to the nearest free point', () => {
    const path = planPath({ north: 0, east: 0 }, { north: 38, east: 0 }, WORLD);   // OB5's centre
    const end = path.at(-1);
    expect(segmentClear(end, end, WORLD)).toBe(true);
    expect(Math.hypot(end.north - 38, end.east)).toBeLessThan(6);
  });

  it('returns null when the goal is walled off', () => {
    const wall = [{ north: 20, east: 0, sizeN: 1, sizeE: 100 }];
    expect(planPath({ north: 0, east: 0 }, { north: 40, east: 0 }, { obstacles: wall, fence: FENCE })).toBeNull();
  });
});
