// Route planning for the browser simulator's clear corridor, in metres N/E.
// Coverage counts flown lanes. It does not model a camera or target detection.
const FleetSearch = (() => {
  const limits = typeof module !== 'undefined'
    ? require('./flight-model.js')
    : { FLIGHT_LIMITS, MANUAL_FLIGHT_MAX_DRONES };

  const FLEET_SEARCH_AREA = Object.freeze({ nMin: 5, nMax: 20, eMin: -3, eMax: 7.5 });
  const SEARCH_LANE_SPACING = 1.75;
  const SEARCH_CLEARANCE = .22;

  function planSearchLanes(area, drones) {
    const { nMin, nMax, eMin, eMax } = area;
    const bounds = FLEET_SEARCH_AREA;
    if (![nMin, nMax, eMin, eMax].every(Number.isFinite) ||
        nMin < bounds.nMin || nMax > bounds.nMax || nMax - nMin < 2 ||
        eMin < bounds.eMin || eMax > bounds.eMax || eMax - eMin < SEARCH_LANE_SPACING ||
        !Number.isInteger(drones) || drones < 1 || drones > limits.MANUAL_FLIGHT_MAX_DRONES) return [];

    const count = Math.floor((eMax - eMin) / SEARCH_LANE_SPACING);
    const width = (eMax - eMin) / count;
    return Array.from({ length: count }, (_, index) => ({
      east: eMin + (index + .5) * width,
      nMin, nMax,
      start: index % 2 === 0 ? nMin : nMax,
      end: index % 2 === 0 ? nMax : nMin,
      drone: Math.floor(index * Math.min(drones, count) / count),
      phase: 'approach',
    }));
  }

  function releaseSearchLanes(lanes, drone) {
    let released = 0;
    for (const lane of lanes) {
      if (lane.drone !== drone || lane.phase === 'complete') continue;
      lane.drone = null;
      lane.phase = 'approach';
      released++;
    }
    return released;
  }

  function assignSearchLanes(lanes, drone) {
    let assigned = 0;
    for (const lane of lanes) {
      if (lane.drone !== null) continue;
      lane.drone = drone;
      assigned++;
    }
    return assigned;
  }

  function searchAltitude(index) {
    return 4 + index * 1.25;
  }

  function searchGuidance(state, lane, altitude, flightLimits = limits.FLIGHT_LIMITS) {
    const vertical = altitude - state.alt;
    const throttle = Math.max(-.7, Math.min(.7, vertical / (vertical >= 0 ? flightLimits.maxClimb : flightLimits.maxDescent)));
    if (Math.abs(vertical) > SEARCH_CLEARANCE) return { throttle };

    const north = (lane.phase === 'scan' ? lane.end : lane.start) - state.north;
    const east = lane.east - state.east;
    const magnitude = Math.hypot(north, east);
    const speed = Math.min(3, magnitude * 1.25);
    const gain = magnitude ? speed / (magnitude * flightLimits.maxHorizontal) : 0;
    const cos = Math.cos(state.yaw), sin = Math.sin(state.yaw);
    return { throttle, forward: (north * cos + east * sin) * gain, right: (-north * sin + east * cos) * gain };
  }

  function advanceSearchLane(state, lane, altitude) {
    if (lane.phase === 'complete') return;
    const north = lane.phase === 'scan' ? lane.end : lane.start;
    if (Math.abs(altitude - state.alt) > SEARCH_CLEARANCE ||
        Math.hypot(north - state.north, lane.east - state.east) > SEARCH_CLEARANCE) return;
    lane.phase = lane.phase === 'scan' ? 'complete' : 'scan';
  }

  return {
    FLEET_SEARCH_AREA, planSearchLanes, releaseSearchLanes, assignSearchLanes,
    searchAltitude, searchGuidance, advanceSearchLane,
  };
})();

if (typeof module !== 'undefined') module.exports = FleetSearch;
