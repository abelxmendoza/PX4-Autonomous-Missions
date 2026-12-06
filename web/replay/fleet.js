// Fleet logic for the swarm controller (Phase 0): several browser-simulated
// drones, which of them are selected, saved groups, and fleet commands.
// Pure functions over plain objects, no DOM: fleet/index.html owns the
// page. Each drone flies the same jMAVSim-style model as the Flight Deck
// (flight-model.js). Loaded as a plain <script> after flight-model.js, and
// imported as CommonJS by the Vitest suite.
//
// Everything here is SIM: never flight evidence.

const FLEET_DEFAULTS = {
  minDrones: 1,
  maxDrones: 6,
  padSpacing: 4,          // m between launch pads, east-west
  minSeparation: 2.5,     // m, the hard floor used by swarm_logic.py
  takeoffStagger: 1.0,    // s between drones taking off together
  groupSlots: 3,          // groups A, B, C
};

const FLEET_COLORS = ['#69f7cd', '#ffb547', '#ff5da2', '#7aa7ff', '#c38bff', '#f4f06b'];
const GROUP_NAMES = ['A', 'B', 'C'];

const FM = (typeof module !== 'undefined' && module.exports) ? require('./flight-model.js') : null;
const fm = name => (FM ? FM[name] : globalThis[name]);

function clampCount(n) {
  const v = Math.round(Number(n) || 0);
  return Math.max(FLEET_DEFAULTS.minDrones, Math.min(FLEET_DEFAULTS.maxDrones, v));
}

// Launch pads on one east-west line through north 0, centred on east 0.
function padLayout(n, spacing = FLEET_DEFAULTS.padSpacing) {
  const count = clampCount(n);
  const pads = [];
  for (let i = 0; i < count; i++) pads.push({ north: 0, east: (i - (count - 1) / 2) * spacing });
  return pads;
}

function createFleet(n, opts = {}) {
  const pads = padLayout(n, opts.padSpacing);
  const vehicles = pads.map((pad, i) => ({
    id: 'D' + (i + 1),
    index: i,
    color: FLEET_COLORS[i % FLEET_COLORS.length],
    pad,
    state: fm('createDroneState')({ north: pad.north, east: pad.east }),
  }));
  return {
    vehicles,
    selected: [vehicles[0].id],
    focus: vehicles[0].id,
    groups: GROUP_NAMES.map(() => []),
    pending: [],            // staggered take-offs: {id, at}
    time: 0,
  };
}

const ids = fleet => fleet.vehicles.map(v => v.id);
const byId = (fleet, id) => fleet.vehicles.find(v => v.id === id) || null;

// Selection keeps fleet order, so "first selected" is predictable.
function ordered(fleet, list) {
  const want = new Set(list);
  return ids(fleet).filter(id => want.has(id));
}

function withSelection(fleet, list) {
  const selected = ordered(fleet, list);
  if (!selected.length) return fleet;
  const focus = selected.includes(fleet.focus) ? fleet.focus : selected[0];
  return { ...fleet, selected, focus };
}

// Pick one drone, or add/remove it from the selection (add = true toggles).
function selectDrone(fleet, id, add = false) {
  if (!byId(fleet, id)) return fleet;
  if (!add) return { ...withSelection(fleet, [id]), focus: id };
  if (fleet.selected.includes(id)) {
    if (fleet.selected.length === 1) return fleet;     // keep at least one
    return withSelection(fleet, fleet.selected.filter(s => s !== id));
  }
  return { ...withSelection(fleet, [...fleet.selected, id]), focus: id };
}

function selectAll(fleet) {
  return withSelection(fleet, ids(fleet));
}

// Focus is the drone the sticks fly and the camera follows. Tab steps it
// through the current selection.
function cycleFocus(fleet, step = 1) {
  const sel = fleet.selected;
  const i = sel.indexOf(fleet.focus);
  return { ...fleet, focus: sel[(i + step + sel.length) % sel.length] };
}

function saveGroup(fleet, slot) {
  if (slot < 0 || slot >= fleet.groups.length) return fleet;
  const groups = fleet.groups.slice();
  groups[slot] = fleet.selected.slice();
  return { ...fleet, groups };
}

function recallGroup(fleet, slot) {
  const group = fleet.groups[slot];
  if (!group || !group.length) return fleet;
  return withSelection(fleet, group);
}

function groupOf(fleet, id) {
  const out = [];
  fleet.groups.forEach((g, i) => { if (g.includes(id)) out.push(GROUP_NAMES[i]); });
  return out;
}

function mapVehicles(fleet, targets, fn) {
  const want = new Set(targets);
  return { ...fleet, vehicles: fleet.vehicles.map(v => (want.has(v.id) ? { ...v, state: fn(v.state, v) } : v)) };
}

// Fleet commands. Targets default to the selection. Returns the new fleet.
function command(fleet, action, targets = fleet.selected) {
  const requestMode = fm('requestMode');
  switch (action) {
    case 'takeoff': {
      // Staggered so the drones leave their pads one after another.
      const queued = new Set(fleet.pending.map(p => p.id));
      const ready = targets.filter(id => {
        const v = byId(fleet, id);
        return v && v.state.mode === 'DISARMED' && !queued.has(id);
      });
      const pending = fleet.pending.concat(ready.map((id, k) => ({ id, at: fleet.time + k * FLEET_DEFAULTS.takeoffStagger })));
      return { ...fleet, pending };
    }
    case 'hold':
      return mapVehicles(fleet, targets, s => requestMode(s, 'HOLD'));
    case 'land': {
      const pending = fleet.pending.filter(p => !targets.includes(p.id));
      return { ...mapVehicles({ ...fleet, pending }, targets, s => (s.landed ? s : requestMode(s, 'LAND'))) };
    }
    case 'allHold':
      return { ...mapVehicles(fleet, ids(fleet), s => requestMode(s, 'HOLD')), pending: [] };
    case 'landAll':
      return { ...mapVehicles(fleet, ids(fleet), s => (s.landed ? s : requestMode(s, 'LAND'))), pending: [] };
    default:
      return fleet;
  }
}

// Closest pair of drones where at least one is in the air.
function separation(fleet) {
  let best = { distance: Infinity, pair: null };
  const vs = fleet.vehicles;
  for (let i = 0; i < vs.length; i++) {
    for (let j = i + 1; j < vs.length; j++) {
      const a = vs[i].state, b = vs[j].state;
      if (a.landed && b.landed) continue;
      const d = Math.hypot(a.north - b.north, a.east - b.east, a.alt - b.alt);
      if (d < best.distance) best = { distance: d, pair: [vs[i].id, vs[j].id] };
    }
  }
  return best;
}

const CENTRE = { throttle: 0, yaw: 0, forward: 0, right: 0 };

// Advance every drone by dt. Only the focus drone takes the pilot's sticks;
// the rest hold where they are. Events carry the drone id.
function stepFleet(fleet, sticks, dt, world = {}, opts = {}) {
  const requestMode = fm('requestMode');
  const stepFlight = fm('stepFlight');
  const applyStickOverride = fm('applyStickOverride');
  const time = fleet.time + dt;
  const events = [];
  const due = new Set(fleet.pending.filter(p => p.at <= time).map(p => p.id));
  const pending = fleet.pending.filter(p => p.at > time);
  const vehicles = fleet.vehicles.map(v => {
    let state = v.state;
    if (due.has(v.id)) {
      state = requestMode(state, 'TAKEOFF');
      if (state.mode === 'TAKEOFF') events.push({ type: 'takeoff', id: v.id });
    }
    const own = v.id === fleet.focus ? (sticks || CENTRE) : CENTRE;
    if (v.id === fleet.focus) state = applyStickOverride(state, own);
    const r = stepFlight(state, own, dt, world, opts);
    for (const ev of r.events) events.push({ ...ev, id: v.id });
    return { ...v, state: r.state };
  });
  const next = { ...fleet, vehicles, pending, time };
  const sep = separation(next);
  if (sep.pair && sep.distance < FLEET_DEFAULTS.minSeparation) {
    events.push({ type: 'separation', pair: sep.pair, distance: sep.distance });
  }
  return { fleet: next, events, separation: sep };
}

if (typeof module !== 'undefined' && module.exports) {
  module.exports = {
    FLEET_DEFAULTS, FLEET_COLORS, GROUP_NAMES,
    clampCount, padLayout, createFleet, selectDrone, selectAll, cycleFocus,
    saveGroup, recallGroup, groupOf, command, separation, stepFleet,
  };
}
