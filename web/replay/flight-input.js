// Keyboard input for the Flight Deck's manual flight: RC Mode 2 sticks on
// the keyboard, plus one-shot pilot actions. Pure functions, no DOM; the
// page owns the event listeners. Loaded as a plain <script> in the page and
// imported as CommonJS by the Vitest suite, like lib.js.
//
// Mode 2 layout: left stick = throttle (up/down) and yaw; right stick =
// pitch (forward/back) and roll (left/right).

const STICK_KEYS = {
  KeyW: ['throttle', 1], KeyS: ['throttle', -1],
  KeyA: ['yaw', -1], KeyD: ['yaw', 1],
  ArrowUp: ['forward', 1], ArrowDown: ['forward', -1],
  ArrowLeft: ['right', -1], ArrowRight: ['right', 1],
  KeyI: ['forward', 1], KeyK: ['forward', -1],
  KeyJ: ['right', -1], KeyL: ['right', 1],
};

// One-shot actions. Take-off is a hold (see ARM_HOLD_S), not a tap, so a
// stray key press cannot launch the drone.
const ACTION_KEYS = {
  Space: 'arm',
  KeyG: 'land',
  KeyH: 'hold',
  KeyC: 'camera',
  KeyQ: 'slower',
  KeyE: 'faster',
  KeyR: 'reset',
  KeyV: 'fpv',
  KeyT: 'tabletop',
  KeyF: 'fog',
  KeyN: 'newworld',
  Slash: 'guide',
  F1: 'guide',
};

const ARM_HOLD_S = 1.0;
const STICK_RAMP_PER_S = 4;   // keyboard sticks reach full deflection in 0.25 s

// Target stick positions for the set of keys currently held. Opposite keys
// on one axis cancel.
function sticksFromKeys(held) {
  const out = { throttle: 0, yaw: 0, forward: 0, right: 0 };
  for (const code of held) {
    const binding = STICK_KEYS[code];
    if (binding) out[binding[0]] += binding[1];
  }
  for (const k of Object.keys(out)) out[k] = Math.max(-1, Math.min(1, out[k]));
  return out;
}

// Move the current sticks toward the target at a fixed rate, so a key press
// feels like pushing a stick rather than a step. Releasing a key returns
// the stick to centre at the same rate.
function rampSticks(current, target, dt, rate = STICK_RAMP_PER_S) {
  const out = {};
  const step = rate * dt;
  for (const k of ['throttle', 'yaw', 'forward', 'right']) {
    const c = current[k] || 0, t = target[k] || 0;
    out[k] = Math.abs(t - c) <= step ? t : c + Math.sign(t - c) * step;
  }
  return out;
}

function actionForKey(code) {
  return ACTION_KEYS[code] || null;
}

function isFlightKey(code) {
  return Boolean(STICK_KEYS[code] || ACTION_KEYS[code]);
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    STICK_KEYS, ACTION_KEYS, ARM_HOLD_S, STICK_RAMP_PER_S,
    sticksFromKeys, rampSticks, actionForKey, isFlightKey,
  };
}
