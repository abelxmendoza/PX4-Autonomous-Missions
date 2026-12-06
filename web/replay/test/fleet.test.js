import { describe, it, expect } from 'vitest';
import {
  FLEET_DEFAULTS, clampCount, padLayout, createFleet, selectDrone, selectAll, cycleFocus,
  saveGroup, recallGroup, groupOf, command, separation, stepFleet,
} from '../fleet.js';
import { FLIGHT_LIMITS, requestMode } from '../flight-model.js';

const DT = 1 / 120;
const CENTRE = { throttle: 0, yaw: 0, forward: 0, right: 0 };

function run(fleet, seconds, sticks = CENTRE) {
  const events = [];
  let minSep = Infinity;
  for (let t = 0; t < seconds; t += DT) {
    const r = stepFleet(fleet, sticks, DT);
    fleet = r.fleet;
    events.push(...r.events);
    minSep = Math.min(minSep, r.separation.distance);
  }
  return { fleet, events, minSep };
}

const mode = (fleet, id) => fleet.vehicles.find(v => v.id === id).state.mode;
const st = (fleet, id) => fleet.vehicles.find(v => v.id === id).state;

describe('fleet layout', () => {
  it('clamps the fleet to 1..6 drones', () => {
    expect(clampCount(0)).toBe(1);
    expect(clampCount(4)).toBe(4);
    expect(clampCount(99)).toBe(FLEET_DEFAULTS.maxDrones);
  });

  it('puts every pad well outside the separation floor and centres the line', () => {
    const pads = padLayout(6);
    expect(pads).toHaveLength(6);
    for (let i = 1; i < pads.length; i++) expect(pads[i].east - pads[i - 1].east).toBeGreaterThan(FLEET_DEFAULTS.minSeparation);
    expect(pads[0].east + pads[5].east).toBeCloseTo(0, 9);
  });

  it('starts every drone disarmed on its own pad, D1 selected and focused', () => {
    const f = createFleet(4);
    expect(f.vehicles.map(v => v.id)).toEqual(['D1', 'D2', 'D3', 'D4']);
    expect(f.vehicles.every(v => v.state.mode === 'DISARMED' && v.state.east === v.pad.east)).toBe(true);
    expect(f.selected).toEqual(['D1']);
    expect(f.focus).toBe('D1');
  });
});

describe('selection and groups', () => {
  it('selects one, adds and removes with shift, and never empties the selection', () => {
    let f = createFleet(4);
    f = selectDrone(f, 'D3');
    expect(f.selected).toEqual(['D3']);
    f = selectDrone(f, 'D1', true);
    expect(f.selected).toEqual(['D1', 'D3']);   // fleet order
    expect(f.focus).toBe('D1');
    f = selectDrone(f, 'D1', true);
    expect(f.selected).toEqual(['D3']);
    expect(f.focus).toBe('D3');
    f = selectDrone(f, 'D3', true);
    expect(f.selected).toEqual(['D3']);
    expect(selectDrone(f, 'D9')).toBe(f);
  });

  it('selects all and cycles focus through the selection', () => {
    let f = selectAll(createFleet(3));
    expect(f.selected).toEqual(['D1', 'D2', 'D3']);
    f = cycleFocus(f);
    expect(f.focus).toBe('D2');
    f = cycleFocus(cycleFocus(f));
    expect(f.focus).toBe('D1');
    expect(cycleFocus(f, -1).focus).toBe('D3');
  });

  it('saves and recalls groups', () => {
    let f = createFleet(5);
    f = selectDrone(selectDrone(f, 'D2'), 'D4', true);
    f = saveGroup(f, 0);
    f = selectDrone(f, 'D5');
    expect(recallGroup(f, 1)).toBe(f);           // empty slot: no change
    f = recallGroup(f, 0);
    expect(f.selected).toEqual(['D2', 'D4']);
    expect(groupOf(f, 'D4')).toEqual(['A']);
    expect(groupOf(f, 'D5')).toEqual([]);
  });
});

describe('fleet commands', () => {
  it('takes the selection off one after another and each reaches take-off height', () => {
    let f = selectAll(createFleet(3));
    f = command(f, 'takeoff');
    let r = run(f, 0.5);
    const seen = [...r.events];
    expect(mode(r.fleet, 'D1')).toBe('TAKEOFF');
    expect(mode(r.fleet, 'D2')).toBe('DISARMED');
    r = run(r.fleet, 1.0);
    seen.push(...r.events);
    expect(mode(r.fleet, 'D2')).toBe('TAKEOFF');
    expect(mode(r.fleet, 'D3')).toBe('DISARMED');
    r = run(r.fleet, 6);
    seen.push(...r.events);
    for (const id of ['D1', 'D2', 'D3']) {
      expect(mode(r.fleet, id)).toBe('POSCTL');
      expect(st(r.fleet, id).alt).toBeGreaterThan(FLIGHT_LIMITS.takeoffAltitude - 0.3);
    }
    expect(seen.filter(e => e.type === 'takeoff').map(e => e.id)).toEqual(['D1', 'D2', 'D3']);
  });

  it('only commands the selected drones', () => {
    let f = selectDrone(createFleet(3), 'D2');
    f = command(f, 'takeoff');
    const r = run(f, 1);
    expect(mode(r.fleet, 'D1')).toBe('DISARMED');
    expect(mode(r.fleet, 'D2')).toBe('TAKEOFF');
  });

  it('flies only the focus drone with the sticks; the others hold their place', () => {
    let f = selectAll(createFleet(2));
    f = command(f, 'takeoff');
    let r = run(f, 6);
    const before = st(r.fleet, 'D2');
    r = run(r.fleet, 2, { throttle: 0, yaw: 0, forward: 1, right: 0 });
    expect(st(r.fleet, 'D1').north).toBeGreaterThan(5);
    expect(Math.abs(st(r.fleet, 'D2').north - before.north)).toBeLessThan(0.3);
  });

  it('ALL HOLD stops everyone and cancels queued take-offs', () => {
    let f = selectAll(createFleet(3));
    f = command(f, 'takeoff');
    let r = run(f, 0.3);
    f = command(r.fleet, 'allHold');
    expect(f.pending).toEqual([]);
    expect(mode(f, 'D1')).toBe('HOLD');
    r = run(f, 3);
    expect(mode(r.fleet, 'D2')).toBe('DISARMED');
    expect(mode(r.fleet, 'D3')).toBe('DISARMED');
  });

  it('land all brings every drone down and disarms it', () => {
    let f = selectAll(createFleet(3));
    f = command(f, 'takeoff');
    let r = run(f, 7);
    f = command(r.fleet, 'landAll');
    r = run(f, 8);
    for (const v of r.fleet.vehicles) {
      expect(v.state.mode).toBe('DISARMED');
      expect(v.state.alt).toBeLessThan(0.05);
    }
    expect(r.events.filter(e => e.type === 'landed')).toHaveLength(3);
  });

  it('lands a drone still waiting to take off by dropping it from the queue', () => {
    let f = selectAll(createFleet(3));
    f = command(f, 'takeoff');
    f = command(f, 'land', ['D3']);
    expect(f.pending.map(p => p.id)).toEqual(['D1', 'D2']);
  });
});

describe('separation', () => {
  it('ignores drones that are all on the ground', () => {
    expect(separation(createFleet(4)).pair).toBeNull();
  });

  it('reports the closest airborne pair and flags it under 2.5 m', () => {
    let f = selectAll(createFleet(2));
    f = command(f, 'takeoff');
    let r = run(f, 6);
    expect(r.events.some(e => e.type === 'separation')).toBe(false);
    // Fly D1 sideways into D2 (4 m east of it).
    r = run(r.fleet, 3, { throttle: 0, yaw: 0, forward: 0, right: 1 });
    const flagged = r.events.find(e => e.type === 'separation');
    expect(flagged).toBeTruthy();
    expect(flagged.pair).toEqual(['D1', 'D2']);
    expect(flagged.distance).toBeLessThan(FLEET_DEFAULTS.minSeparation);
  });
});

describe('performance', () => {
  it('steps six drones for 10 simulated seconds well inside real time', () => {
    let f = command(selectAll(createFleet(6)), 'takeoff');
    const t0 = performance.now();
    run(f, 10);
    expect(performance.now() - t0).toBeLessThan(5000);
  });
});

// Keep requestMode imported for clarity of what fleet.js wraps.
void requestMode;

describe('click to go', () => {
  it('sends the selection to a point, keeping each drone\'s offset, and holds there', async () => {
    const { goTo } = await import('../fleet.js');
    let f = selectAll(createFleet(3));          // pads at east -4, 0, 4
    f = command(f, 'takeoff');
    let r = run(f, 6);
    f = goTo(r.fleet, { north: 20, east: 5 });
    expect(Object.keys(f.targets)).toEqual(['D1', 'D2', 'D3']);
    expect(f.targets.D1).toEqual([{ north: 20, east: 1, goal: true }]);
    r = run(f, 12);
    const want = { D1: 1, D2: 5, D3: 9 };
    for (const v of r.fleet.vehicles) {
      expect(Math.abs(v.state.north - 20), v.id).toBeLessThan(0.8);
      expect(Math.abs(v.state.east - want[v.id]), v.id).toBeLessThan(0.8);
      expect(Math.hypot(v.state.vn, v.state.ve), v.id).toBeLessThan(0.5);
    }
    expect(r.fleet.targets).toEqual({});
    expect(r.events.filter(e => e.type === 'arrived')).toHaveLength(3);
    expect(r.minSep).toBeGreaterThan(FLEET_DEFAULTS.minSeparation);
  });

  it('flies at no more than the cruise speed', async () => {
    const { goTo } = await import('../fleet.js');
    let f = command(createFleet(1), 'takeoff');
    let r = run(f, 6);
    f = goTo(r.fleet, { north: 40, east: 0 });
    let top = 0;
    for (let t = 0; t < 8; t += DT) {
      const s = stepFleet(f, CENTRE, DT);
      f = s.fleet;
      top = Math.max(top, Math.hypot(st(f, 'D1').vn, st(f, 'D1').ve));
    }
    expect(top).toBeLessThan(FLEET_DEFAULTS.cruiseSpeed + 0.5);
    expect(top).toBeGreaterThan(FLEET_DEFAULTS.cruiseSpeed - 0.5);
  });

  it('takes grounded drones off first, then flies them there', async () => {
    const { goTo } = await import('../fleet.js');
    let f = goTo(createFleet(2), { north: 10, east: 0 }, ['D2']);
    expect(f.pending.map(p => p.id)).toEqual(['D2']);
    const r = run(f, 12);
    expect(st(r.fleet, 'D2').north).toBeGreaterThan(9.2);
    expect(mode(r.fleet, 'D1')).toBe('DISARMED');
  });

  it('hold and ALL HOLD cancel the goal; the pilot\'s sticks cancel the focus drone\'s goal', async () => {
    const { goTo } = await import('../fleet.js');
    let f = selectAll(command(selectAll(createFleet(2)), 'takeoff'));
    let r = run(f, 6);
    f = goTo(r.fleet, { north: 30, east: 0 });
    expect(command(f, 'hold', ['D2']).targets.D2).toBeUndefined();
    expect(command(f, 'allHold').targets).toEqual({});
    r = run(f, 1, { throttle: 0, yaw: 0, forward: 0, right: 1 });
    expect(r.fleet.targets.D1).toBeUndefined();
    expect(r.fleet.targets.D2).toBeDefined();
    expect(r.events.some(e => e.type === 'goto-cancelled' && e.id === 'D1')).toBe(true);
  });
});

describe('routes around obstacles', () => {
  const OB = [{ name: 'BOX', north: 15, east: 0, sizeN: 4, sizeE: 6, h: 10 }];
  const WORLD = { obstacles: OB, fence: { nMin: -5, nMax: 40, eMin: -20, eMax: 20, altMax: 15 } };

  it('plans around a box in the way and arrives without touching it', async () => {
    const { goTo } = await import('../fleet.js');
    let f = command(createFleet(1), 'takeoff');
    let r = run(f, 6);
    f = goTo(r.fleet, { north: 30, east: 0 }, ['D1'], { world: WORLD });
    expect(f.targets.D1.length).toBeGreaterThan(1);
    const events = [];
    for (let t = 0; t < 20; t += DT) {
      const s = stepFleet(f, CENTRE, DT, WORLD);
      f = s.fleet;
      events.push(...s.events);
    }
    expect(events.some(e => e.type === 'contact')).toBe(false);
    expect(events.some(e => e.type === 'waypoint')).toBe(true);
    expect(events.some(e => e.type === 'arrived')).toBe(true);
    expect(Math.hypot(st(f, 'D1').north - 30, st(f, 'D1').east)).toBeLessThan(0.8);
  });

  it('appends a second destination to the route', async () => {
    const { goTo } = await import('../fleet.js');
    let f = command(createFleet(1), 'takeoff');
    f = goTo(f, { north: 5, east: 10 }, ['D1'], { world: WORLD });
    f = goTo(f, { north: 30, east: 10 }, ['D1'], { world: WORLD, append: true });
    expect(f.targets.D1.at(0)).toEqual({ north: 5, east: 10, goal: true });
    expect(f.targets.D1.at(-1)).toEqual({ north: 30, east: 10, goal: true });
    const r = run(f, 20);
    expect(Math.hypot(st(r.fleet, 'D1').north - 30, st(r.fleet, 'D1').east - 10)).toBeLessThan(0.8);
  });
});

describe('exploring unknown maps', () => {
  it('flies into the unknown, finds the walls of a maze and re-plans until it reaches the far side', async () => {
    const { goTo, replan } = await import('../fleet.js');
    const { mazeWorld } = await import('../fleet-worlds.js');
    const { createFog, reveal, knownWorld } = await import('../fog.js');
    const world = mazeWorld(7);
    const fog = createFog(world.fence);
    let f = command(createFleet(1), 'takeoff');
    f = run(f, 4).fleet;
    // Goal: the maze exit, planned only around what has been seen.
    f = goTo(f, { north: world.exit.north + 3, east: world.exit.east }, ['D1'], { world: knownWorld(world, fog) });
    expect(f.targets.D1).toHaveLength(1);           // nothing known yet: a straight line
    let replans = 0, contacts = 0;
    for (let t = 0; t < 150 && f.targets.D1; t += 0.1) {
      const s = st(f, 'D1');
      const found = reveal(fog, s, world.sensorRange, world.obstacles, true);
      if (found.length) {
        const r = replan(f, knownWorld(world, fog), found.map(i => world.obstacles[i]));
        if (r.replanned.length) replans++;
        expect(r.unreachable).toEqual([]);
        f = r.fleet;
      }
      for (let k = 0; k < 12; k++) {
        const r = stepFleet(f, CENTRE, DT, world);
        contacts += r.events.filter(e => e.type === 'contact').length;
        f = r.fleet;
      }
    }
    expect(f.targets.D1).toBeUndefined();            // arrived
    expect(Math.hypot(st(f, 'D1').north - world.exit.north - 3, st(f, 'D1').east - world.exit.east)).toBeLessThan(1);
    expect(replans).toBeGreaterThan(2);
    expect(contacts).toBe(0);
    expect(fog.found.size).toBeLessThan(world.obstacles.length);  // it did not have to see everything
  });

  it('crosses the forest to the far edge without touching a trunk', async () => {
    const { goTo, replan } = await import('../fleet.js');
    const { forestWorld } = await import('../fleet-worlds.js');
    const { createFog, reveal, knownWorld } = await import('../fog.js');
    const world = forestWorld(3);
    const fog = createFog(world.fence);
    let f = command(createFleet(1), 'takeoff');
    f = run(f, 4).fleet;
    f = goTo(f, { north: 72, east: 5 }, ['D1'], { world: knownWorld(world, fog) });
    let contacts = 0;
    for (let t = 0; t < 120 && f.targets.D1; t += 0.1) {
      const found = reveal(fog, st(f, 'D1'), world.sensorRange, world.obstacles, true);
      if (found.length) f = replan(f, knownWorld(world, fog), found.map(i => world.obstacles[i])).fleet;
      for (let k = 0; k < 12; k++) {
        const r = stepFleet(f, CENTRE, DT, world);
        contacts += r.events.filter(e => e.type === 'contact').length;
        f = r.fleet;
      }
    }
    expect(f.targets.D1).toBeUndefined();
    expect(Math.hypot(st(f, 'D1').north - 72, st(f, 'D1').east - 5)).toBeLessThan(1);
    expect(contacts).toBe(0);
  });
});
