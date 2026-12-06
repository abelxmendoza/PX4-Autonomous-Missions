// Minimal MAVLink 2 codec for the QGroundControl bridge: only the messages
// the bridge sends and reads. Field order is MAVLink wire order (largest
// type first, extensions last), checked against pymavlink's common.xml.
// No dependencies; CommonJS so Vitest and Node both load it.

'use strict';

// Each field: [name, type, arrayLength?]. Types: u8 i8 u16 i16 u32 i32 u64 f32 char.
const MESSAGES = {
  HEARTBEAT: { id: 0, crc: 50, fields: [['custom_mode', 'u32'], ['type', 'u8'], ['autopilot', 'u8'], ['base_mode', 'u8'], ['system_status', 'u8'], ['mavlink_version', 'u8']] },
  SYS_STATUS: { id: 1, crc: 124, fields: [['present', 'u32'], ['enabled', 'u32'], ['health', 'u32'], ['load', 'u16'], ['voltage_battery', 'u16'], ['current_battery', 'i16'], ['drop_rate_comm', 'u16'], ['errors_comm', 'u16'], ['errors_count1', 'u16'], ['errors_count2', 'u16'], ['errors_count3', 'u16'], ['errors_count4', 'u16'], ['battery_remaining', 'i8']] },
  SET_MODE: { id: 11, crc: 89, fields: [['custom_mode', 'u32'], ['target_system', 'u8'], ['base_mode', 'u8']] },
  PARAM_REQUEST_READ: { id: 20, crc: 214, fields: [['param_index', 'i16'], ['target_system', 'u8'], ['target_component', 'u8'], ['param_id', 'char', 16]] },
  PARAM_REQUEST_LIST: { id: 21, crc: 159, fields: [['target_system', 'u8'], ['target_component', 'u8']] },
  PARAM_VALUE: { id: 22, crc: 220, fields: [['param_value', 'f32'], ['param_count', 'u16'], ['param_index', 'u16'], ['param_id', 'char', 16], ['param_type', 'u8']] },
  PARAM_SET: { id: 23, crc: 168, fields: [['param_value', 'f32'], ['target_system', 'u8'], ['target_component', 'u8'], ['param_id', 'char', 16], ['param_type', 'u8']] },
  GPS_RAW_INT: { id: 24, crc: 24, fields: [['time_usec', 'u64'], ['lat', 'i32'], ['lon', 'i32'], ['alt', 'i32'], ['eph', 'u16'], ['epv', 'u16'], ['vel', 'u16'], ['cog', 'u16'], ['fix_type', 'u8'], ['satellites_visible', 'u8']] },
  ATTITUDE: { id: 30, crc: 39, fields: [['time_boot_ms', 'u32'], ['roll', 'f32'], ['pitch', 'f32'], ['yaw', 'f32'], ['rollspeed', 'f32'], ['pitchspeed', 'f32'], ['yawspeed', 'f32']] },
  GLOBAL_POSITION_INT: { id: 33, crc: 104, fields: [['time_boot_ms', 'u32'], ['lat', 'i32'], ['lon', 'i32'], ['alt', 'i32'], ['relative_alt', 'i32'], ['vx', 'i16'], ['vy', 'i16'], ['vz', 'i16'], ['hdg', 'u16']] },
  MISSION_REQUEST_LIST: { id: 43, crc: 132, fields: [['target_system', 'u8'], ['target_component', 'u8'], ['mission_type', 'u8']] },
  MISSION_COUNT: { id: 44, crc: 221, fields: [['count', 'u16'], ['target_system', 'u8'], ['target_component', 'u8'], ['mission_type', 'u8']] },
  MANUAL_CONTROL: { id: 69, crc: 243, fields: [['x', 'i16'], ['y', 'i16'], ['z', 'i16'], ['r', 'i16'], ['buttons', 'u16'], ['target', 'u8']] },
  VFR_HUD: { id: 74, crc: 20, fields: [['airspeed', 'f32'], ['groundspeed', 'f32'], ['alt', 'f32'], ['climb', 'f32'], ['heading', 'i16'], ['throttle', 'u16']] },
  COMMAND_LONG: { id: 76, crc: 152, fields: [['param1', 'f32'], ['param2', 'f32'], ['param3', 'f32'], ['param4', 'f32'], ['param5', 'f32'], ['param6', 'f32'], ['param7', 'f32'], ['command', 'u16'], ['target_system', 'u8'], ['target_component', 'u8'], ['confirmation', 'u8']] },
  COMMAND_ACK: { id: 77, crc: 143, fields: [['command', 'u16'], ['result', 'u8']] },
  AUTOPILOT_VERSION: { id: 148, crc: 178, fields: [['capabilities', 'u64'], ['uid', 'u64'], ['flight_sw_version', 'u32'], ['middleware_sw_version', 'u32'], ['os_sw_version', 'u32'], ['board_version', 'u32'], ['vendor_id', 'u16'], ['product_id', 'u16'], ['flight_custom_version', 'u8', 8], ['middleware_custom_version', 'u8', 8], ['os_custom_version', 'u8', 8]] },
  HOME_POSITION: { id: 242, crc: 104, fields: [['latitude', 'i32'], ['longitude', 'i32'], ['altitude', 'i32'], ['x', 'f32'], ['y', 'f32'], ['z', 'f32'], ['q', 'f32', 4], ['approach_x', 'f32'], ['approach_y', 'f32'], ['approach_z', 'f32']] },
  EXTENDED_SYS_STATE: { id: 245, crc: 130, fields: [['vtol_state', 'u8'], ['landed_state', 'u8']] },
};

const BY_ID = {};
for (const [name, m] of Object.entries(MESSAGES)) BY_ID[m.id] = { name, ...m };

const SIZE = { u8: 1, i8: 1, char: 1, u16: 2, i16: 2, u32: 4, i32: 4, f32: 4, u64: 8 };

function payloadLength(def) {
  return def.fields.reduce((n, [, t, len]) => n + SIZE[t] * (len || 1), 0);
}

// CRC-16/MCRF4XX (X.25), as MAVLink uses.
function crcAccumulate(byte, crc) {
  let tmp = byte ^ (crc & 0xff);
  tmp = (tmp ^ (tmp << 4)) & 0xff;
  return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
}

function crc16(bytes, start, end, extra) {
  let crc = 0xffff;
  for (let i = start; i < end; i++) crc = crcAccumulate(bytes[i], crc);
  return crcAccumulate(extra, crc);
}

function writeField(view, off, type, v) {
  switch (type) {
    case 'u8': view.setUint8(off, v & 0xff); break;
    case 'char': view.setUint8(off, v & 0xff); break;
    case 'i8': view.setInt8(off, v); break;
    case 'u16': view.setUint16(off, v, true); break;
    case 'i16': view.setInt16(off, v, true); break;
    case 'u32': view.setUint32(off, v >>> 0, true); break;
    case 'i32': view.setInt32(off, v, true); break;
    case 'f32': view.setFloat32(off, v, true); break;
    case 'u64': view.setBigUint64(off, BigInt(Math.max(0, Math.round(v))), true); break;
    default: throw new Error('bad type ' + type);
  }
}

function readField(view, off, type) {
  switch (type) {
    case 'u8': case 'char': return view.getUint8(off);
    case 'i8': return view.getInt8(off);
    case 'u16': return view.getUint16(off, true);
    case 'i16': return view.getInt16(off, true);
    case 'u32': return view.getUint32(off, true);
    case 'i32': return view.getInt32(off, true);
    case 'f32': return view.getFloat32(off, true);
    case 'u64': return Number(view.getBigUint64(off, true));
    default: throw new Error('bad type ' + type);
  }
}

function clampInt(v, type) {
  const r = { u8: [0, 255], i8: [-128, 127], u16: [0, 65535], i16: [-32768, 32767], u32: [0, 4294967295], i32: [-2147483648, 2147483647] }[type];
  if (!r) return v;
  return Math.max(r[0], Math.min(r[1], Math.round(v || 0)));
}

function encodePayload(def, values) {
  const buf = new Uint8Array(payloadLength(def));
  const view = new DataView(buf.buffer);
  let off = 0;
  for (const [name, type, len] of def.fields) {
    const v = values[name];
    if (len) {
      const arr = typeof v === 'string' ? Array.from(v, c => c.charCodeAt(0)) : (v || []);
      for (let i = 0; i < len; i++) {
        writeField(view, off, type, type === 'f32' ? (arr[i] || 0) : clampInt(arr[i] || 0, type === 'char' ? 'u8' : type));
        off += SIZE[type];
      }
    } else {
      writeField(view, off, type, type === 'f32' || type === 'u64' ? (v || 0) : clampInt(v, type));
      off += SIZE[type];
    }
  }
  return buf;
}

// MAVLink 2 frame. Trailing zero bytes of the payload are dropped, as the
// spec requires (at least one byte stays).
function encode(name, values, { sysid = 1, compid = 1, seq = 0 } = {}) {
  const def = MESSAGES[name];
  if (!def) throw new Error('unknown message ' + name);
  let payload = encodePayload(def, values);
  let len = payload.length;
  while (len > 1 && payload[len - 1] === 0) len--;
  payload = payload.subarray(0, len);
  const frame = new Uint8Array(10 + len + 2);
  frame[0] = 0xfd;
  frame[1] = len;
  frame[2] = 0; frame[3] = 0;
  frame[4] = seq & 0xff;
  frame[5] = sysid; frame[6] = compid;
  frame[7] = def.id & 0xff; frame[8] = (def.id >> 8) & 0xff; frame[9] = (def.id >> 16) & 0xff;
  frame.set(payload, 10);
  const crc = crc16(frame, 1, 10 + len, def.crc);
  frame[10 + len] = crc & 0xff;
  frame[11 + len] = crc >> 8;
  return frame;
}

function decodePayload(def, payload) {
  const full = new Uint8Array(payloadLength(def));
  full.set(payload.subarray(0, Math.min(payload.length, full.length)));
  const view = new DataView(full.buffer);
  const out = {};
  let off = 0;
  for (const [name, type, len] of def.fields) {
    if (len) {
      const arr = [];
      for (let i = 0; i < len; i++) { arr.push(readField(view, off, type)); off += SIZE[type]; }
      out[name] = type === 'char'
        ? String.fromCharCode(...arr.slice(0, arr.indexOf(0) < 0 ? len : arr.indexOf(0)))
        : arr;
    } else {
      out[name] = readField(view, off, type);
      off += SIZE[type];
    }
  }
  return out;
}

// Parse every complete MAVLink 2 frame in a datagram. Frames with a bad CRC
// or an unknown id are skipped (an unknown id cannot be CRC-checked).
// MAVLink 1 frames (0xFE) are skipped too: QGC speaks MAVLink 2 once it has
// seen a MAVLink 2 heartbeat.
function parse(bytes) {
  const out = [];
  let i = 0;
  while (i < bytes.length) {
    if (bytes[i] !== 0xfd) { i++; continue; }
    if (i + 12 > bytes.length) break;
    const len = bytes[i + 1];
    const incompat = bytes[i + 2];
    const sigLen = incompat & 0x01 ? 13 : 0;
    const total = 10 + len + 2 + sigLen;
    if (i + total > bytes.length) break;
    const id = bytes[i + 7] | (bytes[i + 8] << 8) | (bytes[i + 9] << 16);
    const def = BY_ID[id];
    if (def) {
      const crc = crc16(bytes, i + 1, i + 10 + len, def.crc);
      const got = bytes[i + 10 + len] | (bytes[i + 11 + len] << 8);
      if (crc === got) {
        out.push({
          name: def.name, id, sysid: bytes[i + 5], compid: bytes[i + 6],
          fields: decodePayload(def, bytes.subarray(i + 10, i + 10 + len)),
        });
      }
    }
    i += total;
  }
  return out;
}

// PX4 custom_mode: main mode in bits 16-23, sub mode in bits 24-31.
const PX4_MAIN = { MANUAL: 1, ALTCTL: 2, POSCTL: 3, AUTO: 4 };
const PX4_AUTO = { READY: 1, TAKEOFF: 2, LOITER: 3, MISSION: 4, RTL: 5, LAND: 6 };

function px4CustomMode(main, sub = 0) {
  return ((main & 0xff) << 16 | (sub & 0xff) << 24) >>> 0;
}

function px4ModeParts(customMode) {
  return { main: (customMode >>> 16) & 0xff, sub: (customMode >>> 24) & 0xff };
}

module.exports = {
  MESSAGES, encode, parse, crc16, px4CustomMode, px4ModeParts, PX4_MAIN, PX4_AUTO,
};
