#!/usr/bin/env node
// QGroundControl bridge for the Flight Deck's browser sim.
//
// The sim runs in the browser page. A web page cannot send UDP, so this
// small Node process sits in between:
//
//   browser page  <-- WebSocket (JSON) -->  bridge  <-- UDP MAVLink 2 -->  QGroundControl
//
// QGroundControl sees a PX4 quadcopter (system 1): heartbeat with PX4 flight
// modes, attitude, position on the map, GPS, battery and landed state. From
// QGC you can take off, land, hold (Loiter), switch to Position mode, set a
// few PX4 parameters, and fly with QGC's virtual joystick or a gamepad
// (MANUAL_CONTROL). The vehicle is the browser SIM, not PX4: nothing it
// reports is flight evidence.
//
// Usage: node qgc-bridge/bridge.js [--ws-port 5761] [--qgc 127.0.0.1:14550]
//                                  [--home 47.397742,8.545594,488]

'use strict';

const dgram = require('dgram');
const { WebSocketServer } = require('ws');
const M = require('./mavlink');

function arg(name, fallback) {
  const i = process.argv.indexOf('--' + name);
  return i > 0 && process.argv[i + 1] ? process.argv[i + 1] : fallback;
}

const WS_PORT = Number(arg('ws-port', 5761));
const [QGC_HOST, QGC_PORT] = (() => {
  const [h, p] = arg('qgc', '127.0.0.1:14550').split(':');
  return [h, Number(p || 14550)];
})();
// PX4 SITL's default home (Zurich), so QGC's map shows something sensible.
const HOME = arg('home', '47.397742,8.545594,488').split(',').map(Number);

const MAV_TYPE_QUADROTOR = 2;
const MAV_AUTOPILOT_PX4 = 12;
const MAV_STATE = { STANDBY: 3, ACTIVE: 4 };
const MAV_RESULT = { ACCEPTED: 0, TEMPORARILY_REJECTED: 1, DENIED: 2, UNSUPPORTED: 3, FAILED: 4 };
const MAV_LANDED = { ON_GROUND: 1, IN_AIR: 2, TAKEOFF: 3, LANDING: 4 };
const CMD = {
  NAV_RETURN_TO_LAUNCH: 20, NAV_LAND: 21, NAV_TAKEOFF: 22, DO_SET_MODE: 176,
  COMPONENT_ARM_DISARM: 400, SET_MESSAGE_INTERVAL: 511, REQUEST_MESSAGE: 512,
  REQUEST_AUTOPILOT_CAPABILITIES: 520,
};

// A few real PX4 parameter names the sim honours. QGC needs a parameter
// list to finish connecting; these are the ones that change the browser model.
const PARAMS = [
  { id: 'MIS_TAKEOFF_ALT', value: 2.5, limit: 'takeoffAltitude' },
  { id: 'MPC_XY_VEL_MAX', value: 12, limit: 'maxHorizontal' },
  { id: 'MPC_Z_VEL_MAX_UP', value: 3, limit: 'maxClimb' },
  { id: 'MPC_Z_VEL_MAX_DN', value: 1.5, limit: 'maxDescent' },
  { id: 'MPC_TILTMAX_AIR', value: 35, limit: 'maxTilt', deg: true },
  { id: 'MPC_LAND_SPEED', value: 0.7, limit: 'landSpeed' },
  { id: 'COM_RC_IN_MODE', value: 1 },          // joystick input from QGC
  { id: 'SYS_AUTOSTART', value: 10017 },       // jMAVSim iris
];
const MAV_PARAM_TYPE_REAL32 = 9;

const udp = dgram.createSocket('udp4');
let gcs = null;                 // {address, port} of QGC once it answers
let gcsLastSeen = 0;
let seq = 0;
let page = null;                // the connected browser page
let sim = null;                 // last state the page sent
const bootTime = Date.now();

function log(...a) { console.log(new Date().toISOString().slice(11, 19), ...a); }

function send(name, fields) {
  const frame = M.encode(name, fields, { sysid: 1, compid: 1, seq: seq++ & 0xff });
  const to = gcs || { address: QGC_HOST, port: QGC_PORT };
  udp.send(frame, to.port, to.address);
}

function toPage(msg) {
  if (page && page.readyState === 1) page.send(JSON.stringify(msg));
}

// ---- vehicle state -> MAVLink ------------------------------------------------

const M_PER_DEG_LAT = 111320;

function geo(s) {
  const lat = HOME[0] + s.north / M_PER_DEG_LAT;
  const lon = HOME[1] + s.east / (M_PER_DEG_LAT * Math.cos(HOME[0] * Math.PI / 180));
  return { lat, lon, altMsl: HOME[2] + s.alt };
}

function px4Mode(s) {
  switch (s.mode) {
    case 'TAKEOFF': return M.px4CustomMode(M.PX4_MAIN.AUTO, M.PX4_AUTO.TAKEOFF);
    case 'HOLD':
    case 'GOTO':   // PX4 flies a reposition in Hold (Loiter)
      return M.px4CustomMode(M.PX4_MAIN.AUTO, M.PX4_AUTO.LOITER);
    case 'LAND': return M.px4CustomMode(M.PX4_MAIN.AUTO, M.PX4_AUTO.LAND);
    default: return M.px4CustomMode(M.PX4_MAIN.POSCTL);
  }
}

function sendHeartbeat() {
  const armed = sim && sim.mode !== 'DISARMED';
  send('HEARTBEAT', {
    custom_mode: sim ? px4Mode(sim) : M.px4CustomMode(M.PX4_MAIN.POSCTL),
    type: MAV_TYPE_QUADROTOR,
    autopilot: MAV_AUTOPILOT_PX4,
    base_mode: 1 | 16 | 64 | (armed ? 128 : 0),   // custom mode, stabilise, manual input, armed
    system_status: armed ? MAV_STATE.ACTIVE : MAV_STATE.STANDBY,
    mavlink_version: 3,
  });
}

function sendSlow() {
  if (!sim) return;
  const g = geo(sim);
  send('SYS_STATUS', { voltage_battery: 16200, current_battery: -1, battery_remaining: 100 });
  send('GPS_RAW_INT', {
    time_usec: (Date.now() - bootTime) * 1000, lat: Math.round(g.lat * 1e7), lon: Math.round(g.lon * 1e7),
    alt: Math.round(g.altMsl * 1000), eph: 80, epv: 120, vel: Math.round(Math.hypot(sim.vn, sim.ve) * 100),
    cog: Math.round(((Math.atan2(sim.ve, sim.vn) * 180 / Math.PI + 360) % 360) * 100), fix_type: 3, satellites_visible: 14,
  });
  const landed = sim.mode === 'TAKEOFF' ? MAV_LANDED.TAKEOFF : sim.mode === 'LAND' ? MAV_LANDED.LANDING
    : sim.landed ? MAV_LANDED.ON_GROUND : MAV_LANDED.IN_AIR;
  send('EXTENDED_SYS_STATE', { vtol_state: 0, landed_state: landed });
  sendHome();
}

function sendHome() {
  send('HOME_POSITION', {
    latitude: Math.round(HOME[0] * 1e7), longitude: Math.round(HOME[1] * 1e7), altitude: Math.round(HOME[2] * 1000),
    q: [1, 0, 0, 0],
  });
}

function sendFast() {
  if (!sim) return;
  const t = Date.now() - bootTime;
  const g = geo(sim);
  const r = sim.rates || [0, 0, 0];
  send('ATTITUDE', { time_boot_ms: t, roll: sim.roll, pitch: sim.pitch, yaw: sim.yaw, rollspeed: r[0], pitchspeed: r[1], yawspeed: r[2] });
  const hdg = ((sim.yaw * 180 / Math.PI) % 360 + 360) % 360;
  send('GLOBAL_POSITION_INT', {
    time_boot_ms: t, lat: Math.round(g.lat * 1e7), lon: Math.round(g.lon * 1e7),
    alt: Math.round(g.altMsl * 1000), relative_alt: Math.round(sim.alt * 1000),
    vx: Math.round(sim.vn * 100), vy: Math.round(sim.ve * 100), vz: Math.round(-sim.vu * 100),
    hdg: Math.round(hdg * 100),
  });
  send('VFR_HUD', {
    airspeed: Math.hypot(sim.vn, sim.ve), groundspeed: Math.hypot(sim.vn, sim.ve), alt: g.altMsl,
    climb: sim.vu, heading: Math.round(hdg), throttle: Math.round((sim.thrust || 0) * 100),
  });
}

// ---- MAVLink from QGC -> page commands -------------------------------------------

function ack(command, result) {
  send('COMMAND_ACK', { command, result });
}

function modeRequest(main, sub) {
  if (main === M.PX4_MAIN.POSCTL || main === M.PX4_MAIN.ALTCTL || main === M.PX4_MAIN.MANUAL) return 'posctl';
  if (main === M.PX4_MAIN.AUTO) {
    if (sub === M.PX4_AUTO.LOITER) return 'hold';
    if (sub === M.PX4_AUTO.LAND) return 'land';
    if (sub === M.PX4_AUTO.TAKEOFF) return 'takeoff';
  }
  return null;
}

function sendParam(i) {
  const p = PARAMS[i];
  send('PARAM_VALUE', { param_value: p.value, param_count: PARAMS.length, param_index: i, param_id: p.id, param_type: MAV_PARAM_TYPE_REAL32 });
}

function paramLimits() {
  const limits = {};
  for (const p of PARAMS) if (p.limit) limits[p.limit] = p.deg ? p.value * Math.PI / 180 : p.value;
  return limits;
}

// Messages addressed to another vehicle on the same link are not ours.
// 0 is broadcast; this sim is system 1, component 1 (the autopilot).
function forUs(f) {
  const sys = f.target_system != null ? f.target_system : f.target;
  if (sys != null && sys !== 0 && sys !== 1) return false;
  if (f.target_component != null && f.target_component !== 0 && f.target_component !== 1) return false;
  return true;
}

function handle(msg) {
  const f = msg.fields;
  if (!forUs(f)) return;
  switch (msg.name) {
    case 'HEARTBEAT':
      return;
    case 'COMMAND_LONG': {
      const c = f.command;
      if (c === CMD.COMPONENT_ARM_DISARM) {
        if (f.param1 >= 0.5) {
          // The sim arms as part of take-off; QGC sends arm then take-off.
          ack(c, MAV_RESULT.ACCEPTED);
        } else if (!sim || sim.landed) {
          toPage({ type: 'command', action: 'disarm' });
          ack(c, MAV_RESULT.ACCEPTED);
        } else {
          ack(c, MAV_RESULT.DENIED);
        }
      } else if (c === CMD.NAV_TAKEOFF) {
        if (sim && sim.mode !== 'DISARMED') return ack(c, MAV_RESULT.DENIED);
        toPage({ type: 'command', action: 'takeoff' });
        ack(c, page ? MAV_RESULT.ACCEPTED : MAV_RESULT.TEMPORARILY_REJECTED);
      } else if (c === CMD.NAV_LAND) {
        toPage({ type: 'command', action: 'land' });
        ack(c, MAV_RESULT.ACCEPTED);
      } else if (c === CMD.DO_SET_MODE) {
        const action = modeRequest(Math.round(f.param2), Math.round(f.param3));
        if (action) toPage({ type: 'command', action });
        ack(c, action ? MAV_RESULT.ACCEPTED : MAV_RESULT.UNSUPPORTED);
      } else if (c === CMD.REQUEST_AUTOPILOT_CAPABILITIES || (c === CMD.REQUEST_MESSAGE && Math.round(f.param1) === 148)) {
        ack(c, MAV_RESULT.ACCEPTED);
        send('AUTOPILOT_VERSION', {
          // MISSION_FLOAT | PARAM_FLOAT | MISSION_INT | COMMAND_INT | SET_POSITION_TARGET_LOCAL | MAVLINK2
          capabilities: 1 | 2 | 4 | 8 | 128 | 8192,
          flight_sw_version: (1 << 24) | (15 << 16) | (0 << 8) | 255,   // reported as PX4 1.15
          uid: 0x51d0f11e,
        });
      } else if (c === CMD.REQUEST_MESSAGE && Math.round(f.param1) === 242) {
        ack(c, MAV_RESULT.ACCEPTED);
        sendHome();
      } else if (c === CMD.SET_MESSAGE_INTERVAL || c === CMD.REQUEST_MESSAGE) {
        ack(c, MAV_RESULT.ACCEPTED);     // the bridge streams at fixed rates
      } else {
        ack(c, MAV_RESULT.UNSUPPORTED);
      }
      return;
    }
    case 'SET_MODE': {
      const { main, sub } = M.px4ModeParts(f.custom_mode);
      const action = modeRequest(main, sub);
      if (action) toPage({ type: 'command', action });
      return;
    }
    case 'MANUAL_CONTROL':
      // PX4 convention: x pitch (forward +), y roll (right +), z throttle
      // 0..1000 with 500 = hold altitude, r yaw (right +).
      toPage({
        type: 'sticks',
        forward: f.x / 1000, right: f.y / 1000, throttle: (f.z - 500) / 500, yaw: f.r / 1000,
      });
      return;
    case 'PARAM_REQUEST_LIST':
      PARAMS.forEach((_, i) => sendParam(i));
      return;
    case 'PARAM_REQUEST_READ': {
      const i = f.param_index >= 0 ? f.param_index : PARAMS.findIndex(p => p.id === f.param_id);
      if (i >= 0 && i < PARAMS.length) sendParam(i);
      return;
    }
    case 'PARAM_SET': {
      const i = PARAMS.findIndex(p => p.id === f.param_id);
      if (i < 0) return;
      PARAMS[i].value = f.param_value;
      sendParam(i);
      toPage({ type: 'limits', limits: paramLimits() });
      log(`param ${f.param_id} = ${f.param_value}`);
      return;
    }
    case 'MISSION_REQUEST_LIST':
      send('MISSION_COUNT', { count: 0, target_system: msg.sysid, target_component: msg.compid, mission_type: f.mission_type });
      return;
    default:
  }
}

udp.on('message', (buf, rinfo) => {
  for (const msg of M.parse(new Uint8Array(buf))) {
    if (msg.sysid === 1) continue;            // our own echo
    if (!gcs || gcs.port !== rinfo.port || gcs.address !== rinfo.address) {
      log(`ground station at ${rinfo.address}:${rinfo.port}`);
    }
    gcs = { address: rinfo.address, port: rinfo.port };
    if (Date.now() - gcsLastSeen > 3000) toPage({ type: 'gcs', connected: true });
    gcsLastSeen = Date.now();
    handle(msg);
  }
});
udp.bind(0);

setInterval(sendHeartbeat, 1000);
setInterval(sendSlow, 1000);
setInterval(sendFast, 50);
setInterval(() => {
  if (gcsLastSeen && Date.now() - gcsLastSeen > 3000) {
    gcsLastSeen = 0;
    toPage({ type: 'gcs', connected: false });
  }
}, 1000);

// ---- page side ---------------------------------------------------------------------

const wss = new WebSocketServer({ host: '127.0.0.1', port: WS_PORT });
wss.on('connection', (ws, req) => {
  if (page && page.readyState === 1) page.close(1000, 'another page connected');
  page = ws;
  log(`page connected from ${req.headers.origin || 'unknown origin'}`);
  toPage({ type: 'hello', qgc: `${QGC_HOST}:${QGC_PORT}`, gcs: Boolean(gcsLastSeen) });
  toPage({ type: 'limits', limits: paramLimits() });
  ws.on('message', data => {
    let msg;
    try { msg = JSON.parse(data); } catch { return; }
    if (msg.type === 'state' && typeof msg.north === 'number') sim = msg;
  });
  ws.on('close', () => {
    if (page === ws) { page = null; sim = null; log('page disconnected'); }
  });
});

log(`QGC bridge: page ws://127.0.0.1:${WS_PORT}  ->  MAVLink UDP ${QGC_HOST}:${QGC_PORT}`);
log('Open the Flight Deck, press "Connect QGC" in the flight panel, and start QGroundControl.');

module.exports = { handle, forUs, geo, px4Mode };
