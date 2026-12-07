// Browser flight model for the Flight Deck's manual flight.
//
// A small, deterministic multicopter model that behaves like PX4 in
// Position mode: the sticks command a velocity and a yaw rate, centred
// sticks hold position, and the aircraft reaches the commanded velocity
// through a first-order response with acceleration and tilt limits. It is
// NOT a physics simulation of PX4 and nothing it produces is flight
// evidence; the page labels every manual flight as SIM.
//
// Pure functions, no DOM, no THREE: loaded as a plain <script> by the page
// (defining globals) and imported as CommonJS by the Vitest suite, like
// lib.js, so the tested code is the code the page runs.
//
// Frame: NED-like horizontal axes (north, east, in metres) and altitude
// above ground (up positive). Yaw is the heading in radians, 0 = north,
// positive clockwise (toward east), as PX4 reports it.

const GRAVITY = 9.81;

const FLIGHT_LIMITS = {
  maxHorizontal: 12,          // m/s, PX4 MPC_XY_VEL_MAX default
  maxClimb: 3,                // m/s, MPC_Z_VEL_MAX_UP
  maxDescent: 1.5,            // m/s, MPC_Z_VEL_MAX_DN
  maxYawRate: Math.PI / 3,    // rad/s (60 deg/s)
  maxTilt: 35 * Math.PI / 180,
  maxVerticalAccel: 4,        // m/s^2
  tau: 0.35,                  // s, velocity response time constant
  takeoffAltitude: 2.5,       // m, PX4 MIS_TAKEOFF_ALT default
  landSpeed: 0.7,             // m/s, MPC_LAND_SPEED default
  bodyRadius: 0.45,           // m, collision radius around the airframe
};

// Speed presets scale the horizontal and vertical limits.
const SPEED_PRESETS = [
  { name: 'slow', scale: 0.35 },
  { name: 'normal', scale: 0.6 },
  { name: 'sport', scale: 1.0 },
];

const MODES = ['DISARMED', 'TAKEOFF', 'POSCTL', 'HOLD', 'LAND'];

function createDroneState(opts = {}) {
  return {
    north: opts.north || 0,
    east: opts.east || 0,
    alt: opts.alt || 0,
    vn: 0, ve: 0, vu: 0,
    yaw: opts.yaw || 0,
    roll: 0, pitch: 0,
    mode: 'DISARMED',
    landed: true,
    time: 0,
  };
}

const MANUAL_FLIGHT_MAX_DRONES = 6;

function createManualFlightDrone(pad, index) {
  const spacing = 2.8;
  const eastSlot = [0, -1, 1][index % 3];
  return createDroneState({
    north: pad.north - Math.floor(index / 3) * spacing,
    east: pad.east + eastSlot * spacing,
  });
}

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function wrapAngle(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

// Sticks are {throttle, yaw, forward, right}, each in [-1, 1]. Returns the
// velocity command in the world frame for the current heading.
function sticksToVelocity(sticks, yaw, limits = FLIGHT_LIMITS, scale = 1) {
  const fwd = clamp(sticks.forward || 0, -1, 1);
  const right = clamp(sticks.right || 0, -1, 1);
  // Diagonal input is limited to the same top speed as a single axis.
  const mag = Math.hypot(fwd, right);
  const k = mag > 1 ? 1 / mag : 1;
  const vmax = limits.maxHorizontal * scale;
  const c = Math.cos(yaw), s = Math.sin(yaw);
  const throttle = clamp(sticks.throttle || 0, -1, 1);
  return {
    vn: (fwd * c - right * s) * k * vmax,
    ve: (fwd * s + right * c) * k * vmax,
    vu: throttle >= 0 ? throttle * limits.maxClimb * scale
      : throttle * limits.maxDescent * Math.max(scale, 0.6),
    yawRate: clamp(sticks.yaw || 0, -1, 1) * limits.maxYawRate,
  };
}

// True when any stick is pushed past the override threshold: PX4 treats
// this as the pilot taking over from an automatic mode.
function sticksActive(sticks, threshold = 0.25) {
  return ['throttle', 'yaw', 'forward', 'right']
    .some(k => Math.abs(sticks[k] || 0) > threshold);
}

// Velocity command for the current mode. Automatic modes ignore the sticks.
function modeCommand(state, sticks, limits, scale) {
  switch (state.mode) {
    case 'POSCTL':
      return sticksToVelocity(sticks, state.yaw, limits, scale);
    case 'TAKEOFF': {
      const err = limits.takeoffAltitude - state.alt;
      return { vn: 0, ve: 0, vu: clamp(1.5 * err, -limits.maxDescent, limits.maxClimb), yawRate: 0 };
    }
    case 'LAND':
      return { vn: 0, ve: 0, vu: -limits.landSpeed, yawRate: 0 };
    case 'HOLD':
    case 'DISARMED':
    default:
      return { vn: 0, ve: 0, vu: 0, yawRate: 0 };
  }
}

// Push the airframe out of any obstacle box it entered. Obstacles use the
// Gazebo world export shape: {name, east, north, sizeE, sizeN, h, roof?}.
function resolveObstacles(next, obstacles, radius, events) {
  for (const ob of obstacles || []) {
    const top = ob.h + ((ob.roof && ob.roof.h) || 0);
    const halfE = ob.sizeE / 2 + radius;
    const halfN = ob.sizeN / 2 + radius;
    const dE = next.east - ob.east;
    const dN = next.north - ob.north;
    if (Math.abs(dE) >= halfE || Math.abs(dN) >= halfN || next.alt >= top + radius) continue;
    const penE = halfE - Math.abs(dE);
    const penN = halfN - Math.abs(dN);
    const penUp = top + radius - next.alt;
    if (penUp <= penE && penUp <= penN) {
      next.alt = top + radius;            // resting on or skimming the roof
      if (next.vu < 0) next.vu = 0;
    } else if (penE <= penN) {
      next.east = ob.east + Math.sign(dE || 1) * halfE;
      next.ve = 0;
    } else {
      next.north = ob.north + Math.sign(dN || 1) * halfN;
      next.vn = 0;
    }
    events.push({ type: 'contact', name: ob.name });
  }
}

// Keep the airframe inside the geofence box {nMin, nMax, eMin, eMax, altMax}.
function resolveFence(next, fence, events) {
  if (!fence) return;
  let hit = false;
  if (next.north < fence.nMin) { next.north = fence.nMin; if (next.vn < 0) next.vn = 0; hit = true; }
  if (next.north > fence.nMax) { next.north = fence.nMax; if (next.vn > 0) next.vn = 0; hit = true; }
  if (next.east < fence.eMin) { next.east = fence.eMin; if (next.ve < 0) next.ve = 0; hit = true; }
  if (next.east > fence.eMax) { next.east = fence.eMax; if (next.ve > 0) next.ve = 0; hit = true; }
  if (next.alt > fence.altMax) { next.alt = fence.altMax; if (next.vu > 0) next.vu = 0; hit = true; }
  if (hit) events.push({ type: 'fence' });
}

// Advance the model by dt seconds. `world` is {obstacles, fence}. Returns
// {state, events}; the input state is not modified.
function stepFlight(state, sticks, dt, world = {}, opts = {}) {
  const limits = opts.limits || FLIGHT_LIMITS;
  const scale = opts.scale == null ? 1 : opts.scale;
  const next = { ...state, time: state.time + dt };
  const events = [];

  if (state.mode === 'DISARMED') {
    next.vn = next.ve = next.vu = 0;
    next.roll = next.pitch = 0;
    return { state: next, events };
  }

  const cmd = modeCommand(state, sticks, limits, scale);

  // Horizontal: first-order response, acceleration capped by max tilt.
  let an = (cmd.vn - state.vn) / limits.tau;
  let ae = (cmd.ve - state.ve) / limits.tau;
  const aMax = GRAVITY * Math.tan(limits.maxTilt);
  const aMag = Math.hypot(an, ae);
  if (aMag > aMax) { an *= aMax / aMag; ae *= aMax / aMag; }
  const au = clamp((cmd.vu - state.vu) / limits.tau, -limits.maxVerticalAccel, limits.maxVerticalAccel);

  next.vn = state.vn + an * dt;
  next.ve = state.ve + ae * dt;
  next.vu = state.vu + au * dt;
  next.north = state.north + next.vn * dt;
  next.east = state.east + next.ve * dt;
  next.alt = state.alt + next.vu * dt;
  next.yaw = wrapAngle(state.yaw + cmd.yawRate * dt);

  // Attitude for display: the tilt that produces this acceleration.
  const c = Math.cos(next.yaw), s = Math.sin(next.yaw);
  const aFwd = an * c + ae * s;
  const aRight = -an * s + ae * c;
  next.pitch = -Math.atan2(aFwd, GRAVITY);   // nose down to accelerate forward
  next.roll = Math.atan2(aRight, GRAVITY);   // right wing down to go right

  resolveObstacles(next, world.obstacles, limits.bodyRadius, events);
  resolveFence(next, world.fence, events);

  // Ground contact.
  if (next.alt <= 0) {
    next.alt = 0;
    if (next.vu < 0) next.vu = 0;
    next.vn *= 0.5; next.ve *= 0.5;
    next.landed = true;
    if (state.mode === 'LAND') {
      next.mode = 'DISARMED';
      next.vn = next.ve = 0;
      next.roll = next.pitch = 0;
      events.push({ type: 'landed' });
    }
  } else {
    next.landed = false;
  }

  if (state.mode === 'TAKEOFF' && next.alt >= limits.takeoffAltitude - 0.1) {
    next.mode = 'POSCTL';
    events.push({ type: 'takeoff-complete' });
  }
  return { state: next, events };
}

// Mode requests from the pilot. Returns the new state, or the same state
// when the request is not allowed in the current mode.
function requestMode(state, mode) {
  if (!MODES.includes(mode)) return state;
  if (mode === 'TAKEOFF') {
    return state.mode === 'DISARMED' ? { ...state, mode: 'TAKEOFF', landed: false } : state;
  }
  if (state.mode === 'DISARMED') return state;   // arm with TAKEOFF first
  if (mode === 'DISARMED') {
    return state.landed ? { ...state, mode: 'DISARMED', vn: 0, ve: 0, vu: 0 } : state;
  }
  return { ...state, mode };
}

// Pilot stick handling on top of the mode: in HOLD or TAKEOFF, pushing the
// sticks past the threshold hands control back to the pilot (POSCTL).
function applyStickOverride(state, sticks) {
  if ((state.mode === 'HOLD' || state.mode === 'TAKEOFF') && sticksActive(sticks)) {
    return { ...state, mode: 'POSCTL' };
  }
  return state;
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    GRAVITY, FLIGHT_LIMITS, SPEED_PRESETS, MODES,
    createDroneState, createManualFlightDrone, MANUAL_FLIGHT_MAX_DRONES, sticksToVelocity, sticksActive, stepFlight,
    requestMode, applyStickOverride, wrapAngle,
  };
}
