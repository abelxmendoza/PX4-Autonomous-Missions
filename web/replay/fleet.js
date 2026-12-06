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
  cruiseSpeed: 5,         // m/s for click-to-go
  arriveRadius: 0.5,      // m: close enough to stop and hold
  waypointRadius: 1.0,    // m: close enough to turn for the next waypoint
  approachGain: 0.8,      // 1/s: slows down over the last few metres
  planClearance: 2.0,     // m kept from obstacle faces when planning (wider than one drone: the fleet keeps its offsets)
};

const FLEET_COLORS = ['#69f7cd', '#ffb547', '#ff5da2', '#7aa7ff', '#c38bff', '#f4f06b'];
const GROUP_NAMES = ['A', 'B', 'C'];

const FM = (typeof module !== 'undefined' && module.exports) ? require('./flight-model.js') : null;
const PP = (typeof module !== 'undefined' && module.exports) ? require('./path-planner.js') : null;
const fm = name => (FM ? FM[name] : globalThis[name]);
const pp = name => (PP ? PP[name] : globalThis[name]);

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
    targets: {},            // routes: id -> [{north, east}, ...], next waypoint first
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

function withoutTargets(fleet, list) {
  const out = { ...fleet.targets };
  for (const id of list) delete out[id];
  return { ...fleet, targets: out };
}

// Send drones to a point on the map. Several drones keep their spacing:
// each goes to the point plus its offset from the group's centre. With a
// world ({obstacles, fence}) each leg is planned around the obstacles.
// append = true adds the point to the end of the current route instead of
// replacing it. Drones still on the ground take off first. Drones with no
// possible path are left alone and listed in fleet.unreachable.
function goTo(fleet, point, list = fleet.selected, opts = {}) {
  const vs = list.map(id => byId(fleet, id)).filter(Boolean);
  if (!vs.length || !point || !Number.isFinite(point.north) || !Number.isFinite(point.east)) return fleet;
  const from = v => {
    const route = opts.append && fleet.targets[v.id];
    return route && route.length ? route[route.length - 1] : { north: v.state.north, east: v.state.east };
  };
  const cn = vs.reduce((a, v) => a + from(v).north, 0) / vs.length;
  const ce = vs.reduce((a, v) => a + from(v).east, 0) / vs.length;
  const targets = { ...fleet.targets };
  const unreachable = [];
  const plan = pp('planPath');
  const limits = opts.limits || (FM ? FM.FLIGHT_LIMITS : FLIGHT_LIMITS);
  for (const v of vs) {
    const start = from(v);
    const goal = { north: point.north + start.north - cn, east: point.east + start.east - ce };
    let leg = [goal];
    if (opts.world && plan) {
      const r = plan(start, goal, planOpts(opts.world, v.state, limits));
      leg = r && r.points;
    }
    if (leg) leg = markGoal(leg);
    if (!leg) { unreachable.push(v.id); continue; }
    targets[v.id] = (opts.append && fleet.targets[v.id] ? fleet.targets[v.id] : []).concat(leg);
  }
  const grounded = vs.filter(v => v.state.mode === 'DISARMED' && targets[v.id]).map(v => v.id);
  return command({ ...fleet, targets, unreachable }, 'takeoff', grounded);
}

function planOpts(world, state, limits) {
  return {
    obstacles: world.obstacles, fence: world.fence,
    alt: Math.max(state.alt, limits.takeoffAltitude),
    clearance: world.clearance != null ? world.clearance : FLEET_DEFAULTS.planClearance,
  };
}

// The last point of a planned leg is where the user clicked: re-planning
// keeps those and replaces the turns in between.
function markGoal(leg) {
  return leg.map((p, i) => (i === leg.length - 1 ? { ...p, goal: true } : p));
}

// Does the rest of a route (from `from` through `route`) pass within
// `clearance` of any of `boxes` that are too tall to fly over at `alt`?
function routeBlocked(from, route, boxes, clearance, alt) {
  const hits = globalThis.segmentHitsBox || (typeof module !== 'undefined' && module.exports ? require('./fog.js').segmentHitsBox : null);
  let a = from;
  for (const b of route) {
    for (const ob of boxes) {
      if (ob.h + ((ob.roof && ob.roof.h) || 0) + 1.0 <= alt) continue;
      if (hits(a.north, a.east, b.north, b.east, ob, Math.max(0, clearance - 0.05))) return true;
    }
    a = b;
  }
  return false;
}

// Re-plan the drones whose routes run into obstacles just found (`found`),
// around everything known in `world`, through the same clicked goals.
// Drones with no way left are stopped and listed in `unreachable`.
function replan(fleet, world, found, opts = {}) {
  const plan = pp('planPath');
  const limits = opts.limits || (FM ? FM.FLIGHT_LIMITS : FLIGHT_LIMITS);
  const targets = { ...fleet.targets };
  const replanned = [], unreachable = [];
  for (const v of fleet.vehicles) {
    const route = targets[v.id];
    if (!route || !route.length || !plan) continue;
    const o = planOpts(world, v.state, limits);
    const pos = { north: v.state.north, east: v.state.east };
    if (!routeBlocked(pos, route, found, o.clearance, o.alt)) continue;
    let goals = route.filter(p => p.goal);
    if (!goals.length) goals = [route[route.length - 1]];
    let from = pos, out = [];
    for (const g of goals) {
      const r = plan(from, g, o);
      if (!r) break;
      out = out.concat(markGoal(r.points));
      from = r.goal;
    }
    if (out.length) { targets[v.id] = out; replanned.push(v.id); }
    else { delete targets[v.id]; unreachable.push(v.id); }
  }
  if (!replanned.length && !unreachable.length) return { fleet, replanned, unreachable };
  return { fleet: { ...fleet, targets }, replanned, unreachable };
}

// Stick positions that fly a drone toward a waypoint at cruise speed.
// The last waypoint is approached slowly and returns null on arrival;
// a waypoint with more to come is only eased into, for the corner.
function sticksToward(state, goal, limits, last = true) {
  const dn = goal.north - state.north, de = goal.east - state.east;
  const dist = Math.hypot(dn, de);
  if (last && dist < FLEET_DEFAULTS.arriveRadius && Math.hypot(state.vn, state.ve) < 0.4) return null;
  const speed = last ? Math.min(FLEET_DEFAULTS.cruiseSpeed, FLEET_DEFAULTS.approachGain * dist)
    : Math.min(FLEET_DEFAULTS.cruiseSpeed, 1.2 * dist + 1.5);
  const vn = dist > 1e-6 ? dn / dist * speed : 0, ve = dist > 1e-6 ? de / dist * speed : 0;
  const c = Math.cos(state.yaw), s = Math.sin(state.yaw);
  const vmax = limits.maxHorizontal;
  return { throttle: 0, yaw: 0, forward: (vn * c + ve * s) / vmax, right: (-vn * s + ve * c) / vmax };
}

// Fleet commands. Targets default to the selection. Returns the new fleet.
function command(fleet, action, targets = fleet.selected) {
  const requestMode = fm('requestMode');
  if (action === 'hold' || action === 'land') fleet = withoutTargets(fleet, targets);
  if (action === 'allHold' || action === 'landAll') fleet = { ...fleet, targets: {} };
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
  const sticksActive = fm('sticksActive');
  const limits = opts.limits || (FM ? FM.FLIGHT_LIMITS : FLIGHT_LIMITS);
  const due = new Set(fleet.pending.filter(p => p.at <= time).map(p => p.id));
  const pending = fleet.pending.filter(p => p.at > time);
  const targets = { ...fleet.targets };
  const vehicles = fleet.vehicles.map(v => {
    let state = v.state;
    if (due.has(v.id)) {
      state = requestMode(state, 'TAKEOFF');
      if (state.mode === 'TAKEOFF') events.push({ type: 'takeoff', id: v.id });
    }
    const pilot = v.id === fleet.focus ? (sticks || CENTRE) : CENTRE;
    let own = pilot;
    if (targets[v.id] && v.id === fleet.focus && sticksActive(pilot)) {
      delete targets[v.id];                       // the pilot took over
      events.push({ type: 'goto-cancelled', id: v.id });
    }
    if (targets[v.id] && (state.mode === 'POSCTL' || state.mode === 'HOLD')) {
      let route = targets[v.id];
      // Pass through waypoints that still have more route after them.
      while (route.length > 1 && Math.hypot(route[0].north - state.north, route[0].east - state.east) < FLEET_DEFAULTS.waypointRadius) {
        route = route.slice(1);
        events.push({ type: 'waypoint', id: v.id });
      }
      targets[v.id] = route;
      const auto = sticksToward(state, route[0], limits, route.length === 1);
      if (auto) {
        if (state.mode === 'HOLD') state = requestMode(state, 'POSCTL');
        own = auto;
      } else {
        delete targets[v.id];
        events.push({ type: 'arrived', id: v.id });
      }
    }
    if (v.id === fleet.focus) state = applyStickOverride(state, own);
    const r = stepFlight(state, own, dt, world, opts);
    for (const ev of r.events) events.push({ ...ev, id: v.id });
    return { ...v, state: r.state };
  });
  const next = { ...fleet, vehicles, pending, targets, time };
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
    saveGroup, recallGroup, groupOf, command, goTo, replan, routeBlocked, sticksToward, separation, stepFleet,
  };
}
