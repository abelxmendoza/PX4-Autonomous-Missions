// Browser flight model for the Flight Deck's manual flight.
//
// Two parts, both run in the browser:
//
//  1. Vehicle physics, ported from PX4's jMAVSim simulator
//     (https://github.com/PX4/jMAVSim; DynamicObject.java, Rotor.java,
//     AbstractMulticopter.java, Quadcopter.java; airframe values from
//     Simulator.java). A 6-DoF rigid body: four rotors on an X frame, each
//     with a first-order spin-up, thrust along the body's -z axis, reaction
//     torque for yaw, quadratic air drag, gravity, and the ground. jMAVSim is
//     Copyright (c) 2013, Anton Babushkin, under the BSD 3-Clause licence;
//     see web/replay/THIRD_PARTY_NOTICES.md.
//
//  2. A flight controller in the structure PX4 uses for multicopters: the
//     sticks (Position mode) or the automatic modes give a velocity or
//     position setpoint; a position P loop and a velocity PID give an
//     acceleration; that becomes a tilted thrust vector (tilt limited) and an
//     attitude setpoint; a quaternion attitude P loop gives body rates; a
//     rate PID gives torques; a mixer turns thrust and torques into the four
//     motor commands. Gains follow PX4's defaults where the units match. It
//     is written for this page, not copied from PX4, and it is NOT PX4:
//     nothing it produces is flight evidence, and the page labels every
//     manual flight as SIM.
//
// Pure functions, no DOM, no THREE: loaded as a plain <script> by the page
// (defining globals) and imported as CommonJS by the Vitest suite, like
// lib.js, so the tested code is the code the page runs.
//
// Frames: world NED (north, east, down) for the physics, body FRD (forward,
// right, down). The state also carries altitude above ground (up positive)
// and vertical speed up, for the page. Yaw 0 = north, positive clockwise.

const GRAVITY = 9.81;

// path-planner.js: a global in the page, required under Node (tests).
const Planner = typeof planPath === 'function' ? { planPath } : require('./path-planner.js');

// The jMAVSim default quadcopter (Simulator.java): 0.8 kg, X frame with a
// 0.33 m motor-to-motor diagonal, 4 N per rotor, 0.05 N m rotor torque,
// 5 ms rotor time constant, inertia diag(0.005, 0.005, 0.009) kg m^2,
// translational drag coefficient 0.01.
const AIRFRAME = {
  mass: 0.8,
  armLength: 0.33 / 2,
  rotorThrust: 4.0,
  rotorTorque: 0.05,
  rotorTau: 0.005,
  inertia: [0.005, 0.005, 0.009],
  dragMove: 0.01,
  dragRotate: 0.0005,
};

const FLIGHT_LIMITS = {
  maxHorizontal: 12,          // m/s, PX4 MPC_XY_VEL_MAX default
  maxClimb: 3,                // m/s, MPC_Z_VEL_MAX_UP
  maxDescent: 1.5,            // m/s, MPC_Z_VEL_MAX_DN
  maxYawRate: Math.PI / 3,    // rad/s (60 deg/s), stick yaw rate
  maxTilt: 35 * Math.PI / 180,  // MPC_TILTMAX_AIR
  maxHorizontalAccel: 5,      // m/s^2, MPC_ACC_HOR_MAX: setpoint slew
  maxVerticalAccel: 4,        // m/s^2, MPC_ACC_UP_MAX: setpoint slew
  takeoffAltitude: 2.5,       // m, MIS_TAKEOFF_ALT default
  takeoffSpeed: 1.5,          // m/s, MPC_TKO_SPEED
  landSpeed: 0.7,             // m/s, MPC_LAND_SPEED default
  bodyRadius: 0.45,           // m, collision radius around the airframe
  gotoSpeed: 8,               // m/s at the sport preset, a clicked go-to (scaled by the preset)
  gotoClearance: 1.2,         // m above the tallest roof on a go-to's straight path
  arriveRadius: 0.35,         // m: a go-to has arrived inside this, at low speed
};

// Controller gains. Position and velocity loops use PX4's defaults
// (MPC_XY_P, MPC_XY_VEL_*_ACC, MPC_Z_P, MPC_Z_VEL_*_ACC); the attitude P
// gains are MC_ROLL_P / MC_PITCH_P / MC_YAW_P. The rate loop is written in
// angular acceleration (1/s), so its gains are not PX4's normalised ones.
const GAINS = {
  posXY: 0.95, posZ: 1.0,
  velXY: { p: 1.8, i: 0.4, d: 0.2 },
  velZ: { p: 4.0, i: 2.0, d: 0.0 },
  att: [6.5, 6.5, 2.8],
  rate: { p: [25, 25, 12], i: [5, 5, 3], d: [0.4, 0.4, 0] },
  maxRate: [3.8, 3.8, 3.5],   // rad/s, MC_ROLLRATE_MAX etc. (220/220/200 deg/s)
  thrustMin: 0.08,            // fraction of full thrust while flying (MPC_THR_MIN)
};

// Speed presets scale the horizontal and vertical stick limits.
const SPEED_PRESETS = [
  { name: 'slow', scale: 0.35 },
  { name: 'normal', scale: 0.6 },
  { name: 'sport', scale: 1.0 },
];

const MODES = ['DISARMED', 'TAKEOFF', 'POSCTL', 'HOLD', 'LAND', 'GOTO'];

// ---- small vector and quaternion helpers ([w, x, y, z], body to NED) -------

function clamp(v, lo, hi) {
  return v < lo ? lo : v > hi ? hi : v;
}

function wrapAngle(a) {
  while (a > Math.PI) a -= 2 * Math.PI;
  while (a < -Math.PI) a += 2 * Math.PI;
  return a;
}

function quatMul(a, b) {
  return [
    a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
    a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
    a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
    a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
  ];
}

function quatNormalize(q) {
  const n = Math.hypot(q[0], q[1], q[2], q[3]) || 1;
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

function quatFromYaw(yaw) {
  return [Math.cos(yaw / 2), 0, 0, Math.sin(yaw / 2)];
}

// Rotate a body vector into NED.
function quatRotate(q, v) {
  const [w, x, y, z] = q;
  const tx = 2 * (y * v[2] - z * v[1]);
  const ty = 2 * (z * v[0] - x * v[2]);
  const tz = 2 * (x * v[1] - y * v[0]);
  return [
    v[0] + w * tx + (y * tz - z * ty),
    v[1] + w * ty + (z * tx - x * tz),
    v[2] + w * tz + (x * ty - y * tx),
  ];
}

function quatRotateInv(q, v) {
  return quatRotate([q[0], -q[1], -q[2], -q[3]], v);
}

// ZYX Euler angles (roll, pitch, yaw), as PX4 reports them.
function quatToEuler(q) {
  const [w, x, y, z] = q;
  const roll = Math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y));
  const pitch = Math.asin(clamp(2 * (w * y - z * x), -1, 1));
  const yaw = Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
  return { roll, pitch, yaw };
}

// Rotation matrix with columns bx, by, bz (body axes in NED) to quaternion.
function quatFromAxes(bx, by, bz) {
  const m00 = bx[0], m01 = by[0], m02 = bz[0];
  const m10 = bx[1], m11 = by[1], m12 = bz[1];
  const m20 = bx[2], m21 = by[2], m22 = bz[2];
  const tr = m00 + m11 + m22;
  let q;
  if (tr > 0) {
    const s = Math.sqrt(tr + 1) * 2;
    q = [0.25 * s, (m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s];
  } else if (m00 > m11 && m00 > m22) {
    const s = Math.sqrt(1 + m00 - m11 - m22) * 2;
    q = [(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s];
  } else if (m11 > m22) {
    const s = Math.sqrt(1 + m11 - m00 - m22) * 2;
    q = [(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s];
  } else {
    const s = Math.sqrt(1 + m22 - m00 - m11) * 2;
    q = [(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s];
  }
  return quatNormalize(q);
}

function cross(a, b) {
  return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
}

function normalize(v) {
  const n = Math.hypot(v[0], v[1], v[2]) || 1;
  return [v[0] / n, v[1] / n, v[2] / n];
}

// ---- airframe geometry and mixer ------------------------------------------

// Rotor positions in the body frame (forward, right) and spin direction, in
// PX4's quad X order: 1 front-right CCW, 2 rear-left CCW, 3 front-left CW,
// 4 rear-right CW. A CCW rotor (seen from above) yaws the body clockwise.
function rotorLayout(frame) {
  const a = frame.armLength / Math.SQRT2;
  return [
    { x: a, y: a, spin: 1 },
    { x: -a, y: -a, spin: 1 },
    { x: a, y: -a, spin: -1 },
    { x: -a, y: a, spin: -1 },
  ];
}

// Invert the 4x4 allocation matrix [thrust; roll; pitch; yaw] = B * F.
function invert4(m) {
  const n = 4;
  const a = m.map((row, i) => [...row, ...Array.from({ length: n }, (_, j) => (i === j ? 1 : 0))]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(a[r][c]) > Math.abs(a[p][c])) p = r;
    [a[c], a[p]] = [a[p], a[c]];
    const d = a[c][c];
    for (let j = 0; j < 2 * n; j++) a[c][j] /= d;
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = a[r][c];
      for (let j = 0; j < 2 * n; j++) a[r][j] -= f * a[c][j];
    }
  }
  return a.map(row => row.slice(n));
}

function buildMixer(frame) {
  const rotors = rotorLayout(frame);
  const km = frame.rotorTorque / frame.rotorThrust;
  // Thrust F along body -z at (x, y): roll torque -y F, pitch torque x F.
  const B = [
    rotors.map(() => 1),
    rotors.map(r => -r.y),
    rotors.map(r => r.x),
    rotors.map(r => r.spin * km),
  ];
  return { rotors, km, inv: invert4(B) };
}

const MIXER = buildMixer(AIRFRAME);

function mulVec(m, v) {
  return m.map(row => row.reduce((s, x, i) => s + x * v[i], 0));
}

// Rotor thrusts (N) for a collective thrust and body torques, inside
// [0, fmax]. Roll and pitch keep priority: the collective shifts first, then
// roll/pitch scale down, then yaw takes what headroom is left (as PX4's
// mixer does without airmode).
function allocate(thrust, torque, fmax, mixer = MIXER) {
  const base = mulVec(mixer.inv, [thrust, torque[0], torque[1], 0]);
  const yaw = mulVec(mixer.inv, [0, 0, 0, torque[2]]);
  const mean = thrust / 4;
  let diff = base.map(f => f - mean);
  const lo = Math.min(...diff), hi = Math.max(...diff);
  if (hi - lo > fmax) diff = diff.map(d => d * fmax / (hi - lo));
  const dlo = Math.min(...diff), dhi = Math.max(...diff);
  const m = clamp(mean, -dlo, fmax - dhi);
  const f = diff.map(d => m + d);
  let k = 1;
  for (let i = 0; i < 4; i++) {
    if (yaw[i] > 0) k = Math.min(k, (fmax - f[i]) / yaw[i]);
    else if (yaw[i] < 0) k = Math.min(k, -f[i] / yaw[i]);
  }
  k = clamp(k, 0, 1);
  return f.map((x, i) => clamp(x + k * yaw[i], 0, fmax));
}

// ---- state -------------------------------------------------------------------

function createDroneState(opts = {}) {
  const yaw = opts.yaw || 0;
  return {
    north: opts.north || 0,
    east: opts.east || 0,
    alt: opts.alt || 0,
    vn: 0, ve: 0, vu: 0,
    yaw, roll: 0, pitch: 0,
    q: quatFromYaw(yaw),
    rates: [0, 0, 0],             // body roll, pitch, yaw rates (rad/s)
    rotors: [0, 0, 0, 0],         // spin level per rotor, 0..1
    mode: 'DISARMED',
    landed: true,
    time: 0,
    ctl: freshController(yaw),
  };
}

function freshController(yaw) {
  return {
    vsp: [0, 0, 0],               // slewed velocity setpoint, NED
    lockXY: null,                 // [north, east] position being held
    lockZ: null,                  // down position being held
    velInt: [0, 0, 0],
    rateInt: [0, 0, 0],
    prevVel: [0, 0, 0],
    prevRates: [0, 0, 0],
    yawSp: yaw,
    accFF: [0, 0, 0],
    thrust: 0,                    // last collective thrust, 0..1
  };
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

const STICK_DEADZONE = 0.02;

function slew(cur, target, maxStep) {
  return cur + clamp(target - cur, -maxStep, maxStep);
}

// ---- outer loops: setpoints for the mode -------------------------------------

// Fills ctl.vsp (NED velocity setpoint) and ctl.yawSp for this step, and
// returns the yaw-rate feedforward.
function updateSetpoints(s, ctl, sticks, dt, limits, scale) {
  const pos = [s.north, s.east, -s.alt];
  const vel = [s.vn, s.ve, -s.vu];
  const manual = s.mode === 'POSCTL';
  const st = manual ? sticks : {};
  const cmd = sticksToVelocity(st, s.yaw, limits, scale);
  const hStick = manual && Math.hypot(st.forward || 0, st.right || 0) > STICK_DEADZONE;
  const vStick = manual && Math.abs(st.throttle || 0) > STICK_DEADZONE;
  const vmaxH = limits.maxHorizontal * Math.max(scale, 0.35);
  const aH = limits.maxHorizontalAccel * dt;
  const aV = limits.maxVerticalAccel * dt;

  // Horizontal: sticks give velocity; centred sticks brake, then hold.
  if (s.mode === 'TAKEOFF' || s.mode === 'LAND') {
    if (!ctl.lockXY) ctl.lockXY = [pos[0], pos[1]];
  }
  const before = ctl.vsp.slice();
  ctl.accFF = [0, 0, 0];
  let gotoYawRate = 0;
  if (s.mode === 'GOTO' && s.goto) {
    // Go-to (PX4's reposition): climb first if the path needs it, then fly a
    // straight line at cruise speed, slowing so the drone can stop on the
    // point, and turn to face the direction of travel.
    // A planned path is followed point by point; the drone slows for each
    // turn and stops only on the last point.
    const g = s.goto;
    ctl.lockXY = null;
    ctl.lockZ = -g.alt;
    const path = g.path && g.path.length ? g.path : [{ north: g.north, east: g.east }];
    const leg = Math.min(g.leg || 0, path.length - 1);
    const p = path[leg];
    const last = leg === path.length - 1;
    const dn = p.north - pos[0], de = p.east - pos[1];
    const d = Math.hypot(dn, de);
    const climbing = g.climbFirst && s.alt < g.alt - 0.4;
    const vcruise = Math.min(limits.gotoSpeed * scale, vmaxH);
    const aBrake = 0.5 * limits.maxHorizontalAccel;
    const vTurn = Math.min(2.5, vcruise);
    const v = climbing || d < 1e-6 ? 0
      : last ? Math.min(vcruise, Math.sqrt(2 * aBrake * d), GAINS.posXY * d + 0.2)
        : Math.min(vcruise, Math.sqrt(2 * aBrake * d + vTurn * vTurn));
    const tn = d < 1e-6 ? 0 : v * dn / d, te = d < 1e-6 ? 0 : v * de / d;
    ctl.vsp[0] = slew(ctl.vsp[0], tn, aH);
    ctl.vsp[1] = slew(ctl.vsp[1], te, aH);
    ctl.accFF[0] = (ctl.vsp[0] - before[0]) / dt;
    ctl.accFF[1] = (ctl.vsp[1] - before[1]) / dt;
    if (d > 2) {
      const err = wrapAngle(Math.atan2(de, dn) - ctl.yawSp);
      gotoYawRate = clamp(1.5 * err, -limits.maxYawRate, limits.maxYawRate);
    }
  } else if (hStick) {
    ctl.lockXY = null;
    ctl.vsp[0] = slew(ctl.vsp[0], cmd.vn, aH);
    ctl.vsp[1] = slew(ctl.vsp[1], cmd.ve, aH);
    ctl.accFF[0] = (ctl.vsp[0] - before[0]) / dt;
    ctl.accFF[1] = (ctl.vsp[1] - before[1]) / dt;
  } else if (ctl.lockXY) {
    let vn = GAINS.posXY * (ctl.lockXY[0] - pos[0]);
    let ve = GAINS.posXY * (ctl.lockXY[1] - pos[1]);
    const m = Math.hypot(vn, ve);
    if (m > vmaxH) { vn *= vmaxH / m; ve *= vmaxH / m; }
    ctl.vsp[0] = vn; ctl.vsp[1] = ve;
  } else {
    ctl.vsp[0] = slew(ctl.vsp[0], 0, aH);
    ctl.vsp[1] = slew(ctl.vsp[1], 0, aH);
    ctl.accFF[0] = (ctl.vsp[0] - before[0]) / dt;
    ctl.accFF[1] = (ctl.vsp[1] - before[1]) / dt;
    if (Math.hypot(vel[0], vel[1]) < 0.3 && Math.hypot(ctl.vsp[0], ctl.vsp[1]) < 0.05) {
      ctl.lockXY = [pos[0], pos[1]];
      // What the integrator learned while braking no longer applies.
      ctl.velInt[0] = ctl.velInt[1] = 0;
    }
  }

  // Vertical.
  if (s.mode === 'TAKEOFF') {
    const target = -limits.takeoffAltitude;
    ctl.lockZ = target;
    ctl.vsp[2] = clamp(GAINS.posZ * (target - pos[2]), -limits.takeoffSpeed, limits.maxDescent);
  } else if (s.mode === 'LAND') {
    ctl.lockZ = null;
    ctl.vsp[2] = slew(ctl.vsp[2], limits.landSpeed, aV);
  } else if (vStick) {
    ctl.lockZ = null;
    ctl.vsp[2] = slew(ctl.vsp[2], -cmd.vu, aV);
  } else if (ctl.lockZ != null) {
    ctl.vsp[2] = clamp(GAINS.posZ * (ctl.lockZ - pos[2]), -limits.maxClimb, limits.maxDescent);
  } else {
    ctl.vsp[2] = slew(ctl.vsp[2], 0, aV);
    if (Math.abs(vel[2]) < 0.2 && Math.abs(ctl.vsp[2]) < 0.05) ctl.lockZ = pos[2];
  }

  // Yaw: the stick commands a rate; the setpoint integrates it.
  const yawRate = manual ? cmd.yawRate : gotoYawRate;
  ctl.yawSp = wrapAngle(ctl.yawSp + yawRate * dt);
  return yawRate;
}

// ---- inner loops: velocity -> attitude -> rates -> torques -> motors -------

function controlStep(s, ctl, dt, yawRateFF, frame, limits) {
  const vel = [s.vn, s.ve, -s.vu];
  const fullThrust = 4 * frame.rotorThrust;
  const hover = frame.mass * GRAVITY / fullThrust;

  // Velocity PID (NED) -> acceleration setpoint, plus feedforward: the
  // setpoint's own acceleration (as PX4's trajectory generator supplies)
  // and the airframe's known drag, so the integrator does not have to carry
  // the drag and overshoot when the vehicle slows down.
  const speed = Math.hypot(vel[0], vel[1], vel[2]);
  const ff = ctl.accFF || [0, 0, 0];
  const acc = [0, 0, 0];
  for (let i = 0; i < 3; i++) {
    const g = i < 2 ? GAINS.velXY : GAINS.velZ;
    const err = ctl.vsp[i] - vel[i];
    const dv = (vel[i] - ctl.prevVel[i]) / dt;
    ctl.velInt[i] = clamp(ctl.velInt[i] + g.i * err * dt, i < 2 ? -2 : -4, i < 2 ? 2 : 4);
    acc[i] = g.p * err + ctl.velInt[i] - g.d * dv + ff[i]
      + frame.dragMove * speed * vel[i] / frame.mass;
  }
  ctl.prevVel = vel;

  // Acceleration -> thrust vector, as PX4's PositionControl does: body z
  // points against the horizontal acceleration and gravity, tilt limited.
  let bodyZ = normalize([-acc[0], -acc[1], GRAVITY]);
  const tilt = Math.acos(clamp(bodyZ[2], -1, 1));
  if (tilt > limits.maxTilt) {
    const h = Math.hypot(bodyZ[0], bodyZ[1]) || 1;
    const sT = Math.sin(limits.maxTilt);
    bodyZ = [bodyZ[0] / h * sT, bodyZ[1] / h * sT, Math.cos(limits.maxTilt)];
  }
  let collective = (hover - acc[2] * hover / GRAVITY) / bodyZ[2];
  collective = clamp(collective, GAINS.thrustMin, 1);
  ctl.thrust = collective;
  // bodyZ is the body's z axis (down) in NED; thrust acts along -bodyZ.
  const zAxis = bodyZ;

  // Attitude setpoint from the thrust direction and the yaw setpoint.
  const yC = [-Math.sin(ctl.yawSp), Math.cos(ctl.yawSp), 0];
  const xAxis = normalize(cross(yC, zAxis));
  const yAxis = cross(zAxis, xAxis);
  const qSp = quatFromAxes(xAxis, yAxis, zAxis);

  // Quaternion attitude error -> body rate setpoint.
  let qe = quatMul([s.q[0], -s.q[1], -s.q[2], -s.q[3]], qSp);
  if (qe[0] < 0) qe = qe.map(x => -x);
  const ffBody = quatRotateInv(s.q, [0, 0, yawRateFF]);
  const rateSp = [0, 1, 2].map(i =>
    clamp(2 * GAINS.att[i] * qe[i + 1] + ffBody[i], -GAINS.maxRate[i], GAINS.maxRate[i]));

  // Rate PID in angular acceleration, then torque = J * alpha + w x Jw.
  const J = frame.inertia;
  const w = s.rates;
  const alpha = [0, 1, 2].map(i => {
    const err = rateSp[i] - w[i];
    const dw = (w[i] - ctl.prevRates[i]) / dt;
    ctl.rateInt[i] = clamp(ctl.rateInt[i] + GAINS.rate.i[i] * err * dt, -3, 3);
    return GAINS.rate.p[i] * err + ctl.rateInt[i] - GAINS.rate.d[i] * dw;
  });
  ctl.prevRates = w.slice();
  const Jw = [J[0] * w[0], J[1] * w[1], J[2] * w[2]];
  const gyro = cross(w, Jw);
  const torque = [0, 1, 2].map(i => J[i] * alpha[i] + gyro[i]);

  // Thrust along the body z axis is what holds the vehicle up; the mixer
  // gives each rotor its share.
  const forces = allocate(collective * fullThrust, torque, frame.rotorThrust);
  return forces.map(f => f / frame.rotorThrust);
}

// ---- physics (jMAVSim) ---------------------------------------------------------

function physicsStep(s, controls, dt, frame) {
  // Rotor spin-up: first-order lag (jMAVSim Rotor.update).
  const k = 1 - Math.exp(-dt / frame.rotorTau);
  s.rotors = s.rotors.map((r, i) => r + (controls[i] - r) * k);
  const thrusts = s.rotors.map(r => r * frame.rotorThrust);

  // Force: rotor thrust along body -z, rotated to NED, plus quadratic drag
  // against the air speed (AbstractMulticopter.getForce) and gravity.
  const total = thrusts.reduce((a, b) => a + b, 0);
  const fThrust = quatRotate(s.q, [0, 0, -total]);
  const vel = [s.vn, s.ve, -s.vu];
  const speed = Math.hypot(vel[0], vel[1], vel[2]);
  const acc = [0, 1, 2].map(i =>
    (fThrust[i] - frame.dragMove * speed * vel[i]) / frame.mass + (i === 2 ? GRAVITY : 0));

  // Torque: thrust moments, rotor reaction torque, rotational drag
  // (AbstractMulticopter.getTorque).
  const torque = [0, 0, 0];
  MIXER.rotors.forEach((r, i) => {
    torque[0] += -r.y * thrusts[i];
    torque[1] += r.x * thrusts[i];
    torque[2] += r.spin * MIXER.km * thrusts[i];
  });
  const w = s.rates;
  const wn = Math.hypot(w[0], w[1], w[2]);
  for (let i = 0; i < 3; i++) torque[i] -= frame.dragRotate * wn * w[i];

  // Integrate (DynamicObject.update): position from the old velocity, then
  // velocity, attitude and rates; the ground holds the vehicle while the
  // net force pushes it down.
  const down = -s.alt;
  const onGround = down >= 0 && vel[2] + acc[2] * dt >= 0;
  if (onGround) {
    s.north += 0; s.east += 0;
    s.alt = 0;
    s.vn = s.ve = s.vu = 0;
    s.rates = [0, 0, 0];
    // Sitting on its legs: level, keep the heading.
    s.q = quatFromYaw(quatToEuler(s.q).yaw);
    s.landed = true;
    return;
  }
  s.landed = false;
  s.north += vel[0] * dt;
  s.east += vel[1] * dt;
  s.alt -= vel[2] * dt;
  s.vn += acc[0] * dt;
  s.ve += acc[1] * dt;
  s.vu -= acc[2] * dt;
  if (wn > 0) {
    const half = wn * dt / 2;
    const sn = Math.sin(half) / wn;
    s.q = quatNormalize(quatMul(s.q, [Math.cos(half), w[0] * sn, w[1] * sn, w[2] * sn]));
  }
  const J = frame.inertia;
  const Jw = [J[0] * w[0], J[1] * w[1], J[2] * w[2]];
  const gyro = cross(w, Jw);
  s.rates = [0, 1, 2].map(i => w[i] + (torque[i] - gyro[i]) / J[i] * dt);
}

// ---- world limits ----------------------------------------------------------------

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

// A held position outside the fence would keep pushing into it.
function clampLocks(ctl, fence) {
  if (!fence) return;
  if (ctl.lockXY) {
    ctl.lockXY = [clamp(ctl.lockXY[0], fence.nMin, fence.nMax), clamp(ctl.lockXY[1], fence.eMin, fence.eMax)];
  }
  if (ctl.lockZ != null) ctl.lockZ = Math.max(ctl.lockZ, -fence.altMax);
}

// ---- step ------------------------------------------------------------------------

const MAX_PHYSICS_DT = 1 / 500;

// Advance the model by dt seconds. `world` is {obstacles, fence}. Returns
// {state, events}; the input state is not modified.
function stepFlight(state, sticks, dt, world = {}, opts = {}) {
  const limits = opts.limits || FLIGHT_LIMITS;
  const frame = opts.airframe || AIRFRAME;
  const scale = opts.scale == null ? 1 : opts.scale;
  const events = [];
  const next = {
    ...state,
    q: state.q.slice(), rates: state.rates.slice(), rotors: state.rotors.slice(),
    ctl: {
      ...state.ctl,
      vsp: state.ctl.vsp.slice(), velInt: state.ctl.velInt.slice(),
      rateInt: state.ctl.rateInt.slice(),
      lockXY: state.ctl.lockXY && state.ctl.lockXY.slice(),
    },
    time: state.time + dt,
  };

  if (state.mode === 'DISARMED') {
    next.vn = next.ve = next.vu = 0;
    next.roll = next.pitch = 0;
    next.rates = [0, 0, 0];
    next.rotors = next.rotors.map(r => r * Math.exp(-dt / 0.4));   // props spin down
    return { state: next, events };
  }

  const n = Math.max(1, Math.ceil(dt / MAX_PHYSICS_DT - 1e-9));
  const h = dt / n;
  for (let i = 0; i < n; i++) {
    const ctl = next.ctl;
    const yawFF = updateSetpoints(next, ctl, sticks, h, limits, scale);
    const controls = controlStep(next, ctl, h, yawFF, frame, limits);
    physicsStep(next, controls, h, frame);
    if (next.landed) {
      // Weight on the ground: don't wind the controllers up against it.
      ctl.rateInt = [0, 0, 0];
      ctl.velInt[0] = ctl.velInt[1] = 0;
      if (ctl.velInt[2] > 0) ctl.velInt[2] = 0;
      if (ctl.vsp[2] > 0 && state.mode !== 'LAND') ctl.vsp[2] = 0;
      ctl.lockXY = null;
      if (state.mode === 'LAND') break;
    }
    resolveObstacles(next, world.obstacles, limits.bodyRadius, events);
    resolveFence(next, world.fence, events);
    clampLocks(ctl, world.fence);
  }

  const e = quatToEuler(next.q);
  next.roll = e.roll; next.pitch = e.pitch; next.yaw = e.yaw;

  if (next.landed && state.mode === 'LAND') {
    next.mode = 'DISARMED';
    next.vn = next.ve = next.vu = 0;
    next.roll = next.pitch = 0;
    events.push({ type: 'landed' });
  }
  if (next.mode === 'GOTO' && next.goto && next.goto.path && (next.goto.leg || 0) < next.goto.path.length - 1) {
    const g = next.goto;
    const p = g.path[g.leg || 0];
    const reach = Math.max(1.0, 0.35 * Math.hypot(next.vn, next.ve));
    if (Math.hypot(p.north - next.north, p.east - next.east) < reach) {
      next.goto = { ...g, leg: (g.leg || 0) + 1 };
      if (p.wp != null) events.push({ type: 'waypoint', index: p.wp });
    }
  }
  if (state.mode === 'GOTO' && next.goto) {
    const g = next.goto;
    const onLastLeg = !g.path || (g.leg || 0) >= g.path.length - 1;
    if (onLastLeg && Math.hypot(g.north - next.north, g.east - next.east) < limits.arriveRadius
        && Math.hypot(next.vn, next.ve) < 0.4) {
      next.mode = 'HOLD';
      next.ctl.lockXY = [g.north, g.east];
      next.ctl.lockZ = -g.alt;
      next.goto = null;
      events.push({ type: 'arrived' });
    }
  }
  if (state.mode === 'TAKEOFF' && next.alt >= limits.takeoffAltitude - 0.1) {
    next.mode = 'POSCTL';
    next.ctl.velInt[2] = 0;   // the climb's integrator would overshoot the hold
    events.push({ type: 'takeoff-complete' });
  }
  return { state: next, events };
}

// Mode requests from the pilot. Returns the new state, or the same state
// when the request is not allowed in the current mode.
function requestMode(state, mode) {
  if (!MODES.includes(mode) || mode === 'GOTO') return state;   // GOTO: use requestGoto
  state = state.goto ? { ...state, goto: null } : state;
  if (mode === 'TAKEOFF') {
    if (state.mode !== 'DISARMED') return state;
    const ctl = freshController(state.yaw);
    ctl.lockXY = [state.north, state.east];
    return { ...state, mode: 'TAKEOFF', ctl };
  }
  if (state.mode === 'DISARMED') return state;   // arm with TAKEOFF first
  if (mode === 'DISARMED') {
    return state.landed ? { ...state, mode: 'DISARMED', vn: 0, ve: 0, vu: 0 } : state;
  }
  if (mode === 'HOLD' && state.mode !== 'HOLD') {
    // Brake, then hold where the vehicle stops.
    return { ...state, mode, ctl: { ...state.ctl, lockXY: null, lockZ: null } };
  }
  return { ...state, mode };
}

// Plan a go-to or a route. `waypoints` are ground points ({north, east}),
// flown in order; each is kept inside the fence. The drone keeps its
// altitude (at least the take-off altitude) and the planner (path-planner.js)
// steers around anything too tall to clear. If there is no way around, it
// climbs over the obstacles on the straight line instead. Returns the go-to
// {north, east, alt, path, waypoints, leg, climbFirst, over, detour}, where
// path holds every point to fly through (each waypoint marked with wp).
function planRoute(state, waypoints, world = {}, limits = FLIGHT_LIMITS) {
  const fence = world.fence;
  const m = 0.5;
  const wps = waypoints.map(w => fence
    ? { north: clamp(w.north, fence.nMin + m, fence.nMax - m), east: clamp(w.east, fence.eMin + m, fence.eMax - m) }
    : { north: w.north, east: w.east });
  let alt = Math.max(state.alt, limits.takeoffAltitude);
  const clearance = limits.bodyRadius + 0.8;
  const tryPlan = a => {
    const path = [];
    let from = { north: state.north, east: state.east };
    let length = 0, detour = false;
    for (let i = 0; i < wps.length; i++) {
      const r = Planner.planPath(from, wps[i], { obstacles: world.obstacles, fence, alt: a, clearance });
      if (!r) return null;
      r.points.forEach((p, k) => path.push({ north: p.north, east: p.east, wp: k === r.points.length - 1 ? i : null }));
      if (r.points.length > 1) detour = true;
      wps[i] = r.goal;   // a point inside a building's clearance moves to the nearest free spot
      length += r.length;
      from = r.goal;
    }
    return { path, length, detour };
  };
  let plan = tryPlan(alt);
  let over = null;
  if (!plan) {
    // Boxed in at this height: climb over whatever stands on the straight lines.
    let from = { north: state.north, east: state.east };
    for (const w of wps) {
      const len = Math.hypot(w.north - from.north, w.east - from.east);
      const steps = Math.max(1, Math.ceil(len / 0.25));
      for (const ob of world.obstacles || []) {
        const top = ob.h + ((ob.roof && ob.roof.h) || 0);
        if (top + limits.gotoClearance <= alt) continue;
        for (let i = 0; i <= steps; i++) {
          const t = i / steps;
          const n = from.north + (w.north - from.north) * t, e = from.east + (w.east - from.east) * t;
          if (Math.abs(n - ob.north) < ob.sizeN / 2 + clearance && Math.abs(e - ob.east) < ob.sizeE / 2 + clearance) {
            alt = top + limits.gotoClearance;
            over = ob.name;
            break;
          }
        }
      }
      from = w;
    }
    if (fence) alt = Math.min(alt, fence.altMax - 0.3);
    plan = tryPlan(alt) || { path: wps.map((w, i) => ({ ...w, wp: i })), length: 0, detour: false };
  }
  const goal = wps[wps.length - 1];
  return {
    north: goal.north, east: goal.east, alt,
    path: plan.path, waypoints: wps, leg: 0, length: plan.length,
    climbFirst: alt > state.alt + 0.5, over, detour: plan.detour,
  };
}

// One destination: a route with a single waypoint.
function planGoto(state, north, east, world = {}, limits = FLIGHT_LIMITS) {
  return planRoute(state, [{ north, east }], world, limits);
}

// Start a go-to (see planGoto). Only while flying: not disarmed, not
// landing and not mid take-off.
function requestGoto(state, target) {
  if (!target || !['POSCTL', 'HOLD', 'GOTO'].includes(state.mode)) return state;
  return { ...state, mode: 'GOTO', goto: { ...target }, ctl: { ...state.ctl, lockXY: null } };
}

// Pilot stick handling on top of the mode: in HOLD or TAKEOFF, pushing the
// sticks past the threshold hands control back to the pilot (POSCTL).
function applyStickOverride(state, sticks) {
  if ((state.mode === 'HOLD' || state.mode === 'TAKEOFF' || state.mode === 'GOTO') && sticksActive(sticks)) {
    return { ...state, mode: 'POSCTL', goto: null };
  }
  return state;
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    GRAVITY, AIRFRAME, FLIGHT_LIMITS, GAINS, SPEED_PRESETS, MODES,
    createDroneState, sticksToVelocity, sticksActive, stepFlight,
    requestMode, applyStickOverride, wrapAngle, allocate, quatToEuler,
    planGoto, planRoute, requestGoto,
  };
}
