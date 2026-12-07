import { describe, it, expect } from 'vitest';
import {
  FLIGHT_LIMITS, createDroneState, createManualFlightDrone, sticksToVelocity, sticksActive, stepFlight,
  requestMode, applyStickOverride, wrapAngle,
} from '../flight-model.js';
import {
  sticksFromKeys, rampSticks, actionForKey, isFlightKey, ARM_HOLD_S,
} from '../flight-input.js';

const CENTRE = { throttle: 0, yaw: 0, forward: 0, right: 0 };
const DT = 1 / 250;

function fly(state, sticks, seconds, world = {}, opts = {}) {
  const events = [];
  for (let t = 0; t < seconds; t += DT) {
    const r = stepFlight(state, sticks, DT, world, opts);
    state = r.state;
    events.push(...r.events);
  }
  return { state, events };
}

function airborne(opts = {}) {
  let s = requestMode(createDroneState(opts), 'TAKEOFF');
  return fly(s, CENTRE, 6).state;
}

describe('manual flight spawn layout', () => {
  it('keeps the first drone on the launch pad and spaces six drones at ground level', () => {
    const pad = { north: 0, east: -3 };
    const drones = Array.from({ length: 6 }, (_, index) => createManualFlightDrone(pad, index));
    expect(drones[0]).toEqual(createDroneState(pad));
    for (const [index, drone] of drones.entries()) {
      expect(drone).toMatchObject({ alt: 0, mode: 'DISARMED' });
      expect(drone.north).toBeGreaterThan(-5);
      for (const other of drones.slice(index + 1)) {
        expect(Math.hypot(drone.north - other.north, drone.east - other.east)).toBeGreaterThan(2);
      }
    }
  });
});

describe('sticksToVelocity', () => {
  it('maps forward to the heading and right to 90 degrees clockwise of it', () => {
    const north = sticksToVelocity({ forward: 1 }, 0);
    expect(north.vn).toBeCloseTo(FLIGHT_LIMITS.maxHorizontal);
    expect(north.ve).toBeCloseTo(0);
    const eastHeading = sticksToVelocity({ forward: 1 }, Math.PI / 2);
    expect(eastHeading.vn).toBeCloseTo(0);
    expect(eastHeading.ve).toBeCloseTo(FLIGHT_LIMITS.maxHorizontal);
    const right = sticksToVelocity({ right: 1 }, 0);
    expect(right.ve).toBeCloseTo(FLIGHT_LIMITS.maxHorizontal);
  });

  it('limits diagonals to the single-axis top speed', () => {
    const v = sticksToVelocity({ forward: 1, right: 1 }, 0);
    expect(Math.hypot(v.vn, v.ve)).toBeCloseTo(FLIGHT_LIMITS.maxHorizontal);
  });

  it('uses separate climb and descent limits and scales with the preset', () => {
    expect(sticksToVelocity({ throttle: 1 }, 0).vu).toBeCloseTo(FLIGHT_LIMITS.maxClimb);
    expect(sticksToVelocity({ throttle: -1 }, 0).vu).toBeCloseTo(-FLIGHT_LIMITS.maxDescent);
    expect(sticksToVelocity({ forward: 1 }, 0, FLIGHT_LIMITS, 0.5).vn)
      .toBeCloseTo(FLIGHT_LIMITS.maxHorizontal * 0.5);
  });
});

describe('modes', () => {
  it('stays on the ground until take-off is requested', () => {
    const { state } = fly(createDroneState(), { throttle: 1, forward: 1 }, 2);
    expect(state.mode).toBe('DISARMED');
    expect(state.alt).toBe(0);
    expect(state.north).toBe(0);
  });

  it('takes off to the take-off altitude and hands over to position mode', () => {
    let s = requestMode(createDroneState(), 'TAKEOFF');
    const { state, events } = fly(s, CENTRE, 6);
    expect(state.mode).toBe('POSCTL');
    expect(state.alt).toBeGreaterThan(FLIGHT_LIMITS.takeoffAltitude - 0.2);
    expect(events.some(e => e.type === 'takeoff-complete')).toBe(true);
  });

  it('only allows take-off from the ground and disarm when landed', () => {
    const s = airborne();
    expect(requestMode(s, 'TAKEOFF').mode).toBe('POSCTL');
    expect(requestMode(s, 'DISARMED').mode).toBe('POSCTL');
    expect(requestMode(createDroneState(), 'HOLD').mode).toBe('DISARMED');
  });

  it('lands and disarms', () => {
    const s = requestMode(airborne(), 'LAND');
    const { state, events } = fly(s, CENTRE, 8);
    expect(state.mode).toBe('DISARMED');
    expect(state.alt).toBe(0);
    expect(events.some(e => e.type === 'landed')).toBe(true);
  });

  it('hold ignores the sticks until the pilot pushes past the threshold', () => {
    const s = requestMode(airborne(), 'HOLD');
    const small = { ...CENTRE, forward: 0.1 };
    expect(applyStickOverride(s, small).mode).toBe('HOLD');
    expect(fly(s, small, 2).state.north).toBeCloseTo(0, 3);
    expect(applyStickOverride(s, { ...CENTRE, forward: 0.8 }).mode).toBe('POSCTL');
    expect(sticksActive(CENTRE)).toBe(false);
  });
});

describe('position-mode flight', () => {
  it('hovers in place with centred sticks', () => {
    const s = airborne();
    const { state } = fly(s, CENTRE, 5);
    expect(Math.hypot(state.north, state.east)).toBeLessThan(0.01);
    expect(Math.abs(state.alt - s.alt)).toBeLessThan(0.01);
  });

  it('reaches the commanded speed and leans into the acceleration', () => {
    let s = airborne();
    const first = stepFlight(s, { ...CENTRE, forward: 1 }, DT).state;
    expect(first.pitch).toBeLessThan(0);                // nose down
    expect(Math.abs(first.pitch)).toBeLessThanOrEqual(FLIGHT_LIMITS.maxTilt + 1e-9);
    const { state } = fly(s, { ...CENTRE, forward: 1 }, 4);
    expect(state.vn).toBeCloseTo(FLIGHT_LIMITS.maxHorizontal, 0);
    expect(Math.abs(state.pitch)).toBeLessThan(0.05);    // level at steady speed
  });

  it('coasts to a stop after the stick is released', () => {
    let s = fly(airborne(), { ...CENTRE, forward: 1 }, 3).state;
    const stopped = fly(s, CENTRE, 3).state;
    expect(Math.abs(stopped.vn)).toBeLessThan(0.05);
    expect(stopped.north).toBeGreaterThan(s.north);      // carried some momentum
  });

  it('yaws at the yaw-rate limit and wraps the heading', () => {
    const { state } = fly(airborne(), { ...CENTRE, yaw: 1 }, 1);
    expect(state.yaw).toBeCloseTo(FLIGHT_LIMITS.maxYawRate, 1);
    expect(wrapAngle(3 * Math.PI)).toBeCloseTo(Math.PI);
  });
});

describe('world limits', () => {
  const box = { name: 'OB1', east: 0, north: 10, sizeE: 4, sizeN: 2, h: 6 };

  it('cannot fly through an obstacle', () => {
    const { state, events } = fly(airborne(), { ...CENTRE, forward: 1 }, 4, { obstacles: [box] });
    expect(state.north).toBeLessThanOrEqual(box.north - box.sizeN / 2 - FLIGHT_LIMITS.bodyRadius + 1e-6);
    expect(events.some(e => e.type === 'contact' && e.name === 'OB1')).toBe(true);
  });

  it('can fly over an obstacle', () => {
    let s = fly(airborne(), { ...CENTRE, throttle: 1 }, 3).state;   // ~10 m
    const { events } = fly(s, { ...CENTRE, forward: 1 }, 3, { obstacles: [box] });
    expect(events.some(e => e.type === 'contact')).toBe(false);
  });

  it('is held inside the geofence', () => {
    const fence = { nMin: -5, nMax: 20, eMin: -10, eMax: 10, altMax: 8 };
    const out = fly(airborne(), { ...CENTRE, forward: 1, throttle: 1 }, 6, { fence });
    expect(out.state.north).toBeLessThanOrEqual(fence.nMax);
    expect(out.state.alt).toBeLessThanOrEqual(fence.altMax);
    expect(out.events.some(e => e.type === 'fence')).toBe(true);
  });

  it('never goes below the ground', () => {
    const { state } = fly(airborne(), { ...CENTRE, throttle: -1 }, 6);
    expect(state.alt).toBe(0);
    expect(state.landed).toBe(true);
  });
});

describe('keyboard input', () => {
  it('maps Mode 2 keys to sticks and cancels opposite keys', () => {
    expect(sticksFromKeys(new Set(['KeyW', 'ArrowUp', 'KeyD'])))
      .toEqual({ throttle: 1, yaw: 1, forward: 1, right: 0 });
    expect(sticksFromKeys(new Set(['ArrowLeft', 'ArrowRight'])).right).toBe(0);
    expect(sticksFromKeys(new Set(['KeyJ'])).right).toBe(-1);
  });

  it('ramps sticks instead of stepping them', () => {
    const half = rampSticks(CENTRE, { ...CENTRE, forward: 1 }, 0.125);
    expect(half.forward).toBeCloseTo(0.5);
    const full = rampSticks(half, { ...CENTRE, forward: 1 }, 1);
    expect(full.forward).toBe(1);
  });

  it('names the one-shot actions and requires a held key to arm', () => {
    expect(actionForKey('Space')).toBe('arm');
    expect(actionForKey('KeyG')).toBe('land');
    expect(actionForKey('KeyZ')).toBe(null);
    expect(isFlightKey('ArrowUp')).toBe(true);
    expect(isFlightKey('Tab')).toBe(false);
    expect(ARM_HOLD_S).toBeGreaterThanOrEqual(1);
  });
});
