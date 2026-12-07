import { describe, expect, it } from 'vitest';
import {
  FLEET_SEARCH_AREA, planSearchLanes, releaseSearchLanes, assignSearchLanes,
  searchGuidance, advanceSearchLane,
} from '../fleet-search.js';
import { createDroneState, requestMode, stepFlight } from '../flight-model.js';

describe('simulated fleet search', () => {
  it('allocates adjacent, spaced lanes and rejects invalid or out-of-corridor areas', () => {
    const lanes = planSearchLanes(FLEET_SEARCH_AREA, 3);
    expect(lanes.map(lane => lane.drone)).toEqual([0, 0, 1, 1, 2, 2]);
    expect(lanes[1].east - lanes[0].east).toBeGreaterThanOrEqual(1.5);
    expect(planSearchLanes({ ...FLEET_SEARCH_AREA, nMax: 30 }, 3)).toEqual([]);
    expect(planSearchLanes({ ...FLEET_SEARCH_AREA, eMax: NaN }, 3)).toEqual([]);
    expect(planSearchLanes({ ...FLEET_SEARCH_AREA, eMax: -2 }, 3)).toEqual([]);
  });

  it('preserves completed lanes and restarts interrupted lanes on reassignment', () => {
    const lanes = planSearchLanes(FLEET_SEARCH_AREA, 2);
    lanes[0].phase = 'complete';
    lanes[1].phase = 'scan';
    expect(releaseSearchLanes(lanes, 0)).toBe(2);
    expect(lanes[0]).toMatchObject({ drone: 0, phase: 'complete' });
    expect(lanes[1]).toMatchObject({ drone: null, phase: 'approach' });
    expect(assignSearchLanes(lanes, 1)).toBe(2);
    expect(lanes.every(lane => lane.drone !== null)).toBe(true);
  });

  it('flies both ends of a lane using the flight model with a nonzero heading', () => {
    const [lane] = planSearchLanes(FLEET_SEARCH_AREA, 1);
    let state = requestMode(requestMode(createDroneState({ yaw: Math.PI / 2, alt: 2.5 }), 'TAKEOFF'), 'POSCTL');
    const alt = 4;
    const dt = .004;
    let scanned = false;
    for (let i = 0; i < 10000 && lane.phase !== 'complete'; i++) {
      const sticks = searchGuidance(state, lane, alt);
      state = stepFlight(state, sticks, dt, {}, { scale: 1 }).state;
      advanceSearchLane(state, lane, alt);
      scanned ||= lane.phase === 'scan';
    }
    expect(scanned).toBe(true);
    expect(lane.phase).toBe('complete');
    expect(state.north).toBeCloseTo(lane.nMax, 0);
  });
});
