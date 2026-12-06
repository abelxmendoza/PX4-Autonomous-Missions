import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import {
  FLIGHT_LIMITS, AIRFRAME, GRAVITY, allocate, createDroneState, sticksToVelocity, sticksActive, stepFlight,
  requestMode, applyStickOverride, wrapAngle, planGoto, requestGoto,
} from '../flight-model.js';
import {
  sticksFromKeys, rampSticks, actionForKey, isFlightKey, ARM_HOLD_S, STICK_KEYS, ACTION_KEYS,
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
  it('hovers in place with centred sticks, the rotors carrying the weight', () => {
    const s = airborne();
    const { state } = fly(s, CENTRE, 5);
    expect(Math.hypot(state.north, state.east)).toBeLessThan(0.01);
    expect(Math.abs(state.alt - FLIGHT_LIMITS.takeoffAltitude)).toBeLessThan(0.05);
    const lift = state.rotors.reduce((a, r) => a + r * AIRFRAME.rotorThrust, 0);
    expect(lift).toBeCloseTo(AIRFRAME.mass * GRAVITY, 1);
  });

  it('reaches the commanded speed by tilting, within the tilt limit', () => {
    const s = airborne();
    const early = fly(s, { ...CENTRE, forward: 1 }, 0.3).state;
    expect(early.pitch).toBeLessThan(-0.05);             // nose down to accelerate
    let maxTilt = 0;
    let st = s;
    for (let t = 0; t < 5; t += DT) {
      st = stepFlight(st, { ...CENTRE, forward: 1 }, DT).state;
      maxTilt = Math.max(maxTilt, Math.abs(st.pitch), Math.abs(st.roll));
    }
    expect(maxTilt).toBeLessThanOrEqual(FLIGHT_LIMITS.maxTilt + 0.03);
    expect(st.vn).toBeCloseTo(FLIGHT_LIMITS.maxHorizontal, 0);
    // At a steady 12 m/s the airframe still leans forward against drag.
    expect(st.pitch).toBeLessThan(0);
    expect(Math.abs(st.pitch)).toBeLessThan(0.25);
    expect(Math.abs(st.alt - FLIGHT_LIMITS.takeoffAltitude)).toBeLessThan(0.3);
  });

  it('coasts to a stop after the stick is released', () => {
    let s = fly(airborne(), { ...CENTRE, forward: 1 }, 3).state;
    const stopped = fly(s, CENTRE, 3).state;
    expect(Math.abs(stopped.vn)).toBeLessThan(0.1);
    expect(stopped.north).toBeGreaterThan(s.north);      // carried some momentum
  });

  it('yaws at the yaw-rate limit and wraps the heading', () => {
    const { state } = fly(airborne(), { ...CENTRE, yaw: 1 }, 1);
    // The rotors' reaction torque has to spin the airframe up first.
    expect(Math.abs(state.yaw - FLIGHT_LIMITS.maxYawRate)).toBeLessThan(0.1);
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

describe('jMAVSim physics and the mixer', () => {
  it('gives each rotor an equal share for pure thrust', () => {
    const f = allocate(8, [0, 0, 0], AIRFRAME.rotorThrust);
    f.forEach(x => expect(x).toBeCloseTo(2));
  });

  it('keeps every rotor inside its limits and gives up yaw before roll', () => {
    const f = allocate(15, [0.3, 0, 0.2], AIRFRAME.rotorThrust);
    f.forEach(x => { expect(x).toBeGreaterThanOrEqual(0); expect(x).toBeLessThanOrEqual(AIRFRAME.rotorThrust); });
    const a = AIRFRAME.armLength / Math.SQRT2;
    // Roll torque: the left rotors (2, 3) push harder than the right (1, 4).
    const roll = a * (f[1] + f[2] - f[0] - f[3]);
    expect(roll).toBeCloseTo(0.3, 2);
  });

  it('falls when the rotors cannot hold it and rests on the ground', () => {
    let s = airborne();
    s = { ...s, mode: 'POSCTL' };
    const weak = { ...AIRFRAME, rotorThrust: 1.0 };      // 4 N total < 7.8 N weight
    const { state } = fly(s, CENTRE, 3, {}, { airframe: weak });
    expect(state.alt).toBe(0);
    expect(state.landed).toBe(true);
  });

  it('turns stick input into a coordinated sideways lean', () => {
    const { state } = fly(airborne(), { ...CENTRE, right: 1 }, 0.4);
    expect(state.roll).toBeGreaterThan(0.05);            // right side down
    expect(state.ve).toBeGreaterThan(0);
  });
});

describe('fly-mode keys', () => {
  it('has keys for the FPV window and the controls guide', () => {
    expect(actionForKey('KeyV')).toBe('fpv');
    expect(actionForKey('Slash')).toBe('guide');
    expect(actionForKey('F1')).toBe('guide');
    expect(isFlightKey('KeyV')).toBe(true);
  });

  it('lists every flight key in the controls guide', () => {
    const src = readFileSync(new URL('../fly-mode.js', import.meta.url), 'utf8');
    const listed = new Set([...src.matchAll(/data-code="(\w+)"/g)].map(m => m[1]));
    for (const code of [...Object.keys(STICK_KEYS), ...Object.keys(ACTION_KEYS)]) {
      expect(listed.has(code), code).toBe(true);
    }
  });
});

describe('click-to-go (GOTO)', () => {
  const FENCE = { nMin: -5, nMax: 55, eMin: -23, eMax: 17, altMax: 12 };
  const WALL = { name: 'OB1', north: 10, east: 0, sizeN: 2, sizeE: 6, h: 5 };

  it('flies to the clicked point, stops on it and holds there', () => {
    let s = airborne();
    const target = planGoto(s, 15, 8, { fence: FENCE });
    s = requestGoto(s, target);
    expect(s.mode).toBe('GOTO');
    const r = fly(s, CENTRE, 14, { fence: FENCE }, { scale: 0.6 });
    expect(r.events.some(e => e.type === 'arrived')).toBe(true);
    expect(r.state.mode).toBe('HOLD');
    expect(Math.hypot(r.state.north - 15, r.state.east - 8)).toBeLessThan(0.4);
    expect(r.state.alt).toBeCloseTo(2.5, 0);
    // It turned to face the way it flew.
    expect(Math.abs(wrapAngle(r.state.yaw - Math.atan2(8, 15)))).toBeLessThan(0.15);
  });

  it('climbs over a building on the way instead of hitting it', () => {
    let s = airborne();
    const target = planGoto(s, 20, 0, { fence: FENCE, obstacles: [WALL] });
    expect(target.over).toBe('OB1');
    expect(target.alt).toBeGreaterThan(WALL.h + 1);
    const r = fly(requestGoto(s, target), CENTRE, 20, { fence: FENCE, obstacles: [WALL] }, { scale: 0.6 });
    expect(r.events.some(e => e.type === 'contact')).toBe(false);
    expect(r.state.mode).toBe('HOLD');
    expect(r.state.north).toBeCloseTo(20, 0);
  });

  it('keeps the point inside the fence and refuses while disarmed', () => {
    const s = airborne();
    const t = planGoto(s, 200, -200, { fence: FENCE });
    expect(t.north).toBeLessThanOrEqual(FENCE.nMax);
    expect(t.east).toBeGreaterThanOrEqual(FENCE.eMin);
    const ground = createDroneState();
    expect(requestGoto(ground, t).mode).toBe('DISARMED');
  });

  it('hands control back to the pilot when a stick moves, and HOLD cancels it', () => {
    const s = requestGoto(airborne(), { north: 20, east: 0, alt: 2.5, climbFirst: false });
    const taken = applyStickOverride(s, { ...CENTRE, forward: 1 });
    expect(taken.mode).toBe('POSCTL');
    expect(taken.goto).toBeNull();
    const held = requestMode(s, 'HOLD');
    expect(held.mode).toBe('HOLD');
    expect(held.goto).toBeNull();
  });
});
