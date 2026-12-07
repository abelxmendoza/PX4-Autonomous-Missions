// Fly mode: manual flight of a fleet on the obstacle course, driven by
// the keyboard through the browser flight model (flight-model.js) and the
// Mode 2 key mapping (flight-input.js).
//
// Page glue only. Loaded as a plain <script> after the demo's main script,
// so it uses that script's top-level bindings (scene, drone, camera,
// controls, viewMode, loadMission, ...). Everything a manual flight shows is
// labelled SIM: it is not PX4 and never becomes flight evidence.

const FlyMode = (() => {
  const SUBSTEP = 1 / 250;
  const PANEL_INTERVAL_MS = 100;
  const MESSAGE_MS = 2600;
  const {
    FLEET_SEARCH_AREA, planSearchLanes, releaseSearchLanes, assignSearchLanes,
    searchAltitude, searchGuidance, advanceSearchLane,
  } = FleetSearch;
  const searchColors = ['#7df7c8', '#92c7ff', '#ffd082', '#ffa6d5', '#d9bbff', '#e0fa8c'];
  let searchArea = { ...FLEET_SEARCH_AREA };
  let searchLanes = [];
  let searchPhase = 'plan';
  let dragStart = null;

  let active = false;
  const fleet = [];
  const neutralSticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
  let pilot = null;
  let sticks = neutralSticks;
  const held = new Set();
  let armHeld = 0;          // seconds Space has been held (wall clock)
  let armStartedAt = 0;
  let presetIndex = 1;
  let acc = 0;
  let lastPanel = 0;
  let message = '';
  let messageUntil = 0;
  let lastContact = '';
  const VIEWS = ['chase', 'cam', 'orbit', 'map'];

  const chaseCam = new THREE.PerspectiveCamera(60, innerWidth / innerHeight, 0.1, 500);

  // ---- panel ---------------------------------------------------------------
  const panel = document.createElement('div');
  panel.id = 'flyPanel';
  panel.className = 'fly-panel';
  panel.hidden = true;
  panel.setAttribute('role', 'region');
  panel.setAttribute('aria-label', 'Manual flight');
  panel.innerHTML = `
    <div class="fly-badge" title="A flight model running in your browser. Not PX4 and not flight evidence.">SIM · browser flight model</div>
    <div class="fly-fleet">
      <label>Drone count <select id="flyCount" disabled>
        ${Array.from({ length: MANUAL_FLIGHT_MAX_DRONES }, (_, index) =>
          `<option value="${index + 1}">${index + 1}</option>`).join('')}
      </select></label>
      <label>Piloting <select id="flyPilot" disabled></select></label>
    </div>
    <p id="flyFleetStatus" class="fly-note" role="status" hidden></p>
    <details class="search-plan" id="searchPlan">
      <summary>Search an area</summary>
      <fieldset id="searchBounds" aria-label="Search area in metres">
        <p class="fly-note">Drag a box in the clear corridor, or enter its bounds.</p>
        <canvas id="searchMap" width="216" height="132" aria-hidden="true"></canvas>
        <div class="search-bounds">
          ${Object.entries({ nMin: 'South', nMax: 'North', eMin: 'West', eMax: 'East' })
            .map(([key, name]) => `<label>${name} (m)<input type="number" step="any" data-bound="${key}"></label>`).join('')}
        </div>
      </fieldset>
      <div class="fly-buttons">
        <button type="button" data-fly="search-start">Start search</button>
        <button type="button" data-fly="search-hold">Hold all</button>
        <button type="button" data-fly="search-resume">Resume search</button>
        <button type="button" data-fly="search-land">Land all</button>
        <button type="button" data-fly="search-manual">Take control</button>
        <button type="button" data-fly="search-assign">Assign open lanes</button>
      </div>
      <p id="searchStatus" role="status"></p>
      <progress id="searchProgress" aria-label="Search lanes covered" value="0" max="1"></progress>
      <ul id="searchRoster" class="search-roster" aria-label="Drone assignments"></ul>
    </details>
    <div class="fly-mode-row"><span id="flyMode" class="fly-mode">DISARMED</span><span id="flyPreset" class="fly-preset">normal</span></div>
    <div class="fly-arm" id="flyArmWrap"><div id="flyArm" class="fly-arm-bar"></div><span id="flyArmText">Hold Space to take off</span></div>
    <div class="fly-grid">
      <div><span>Altitude</span><b id="flyAlt">0.0 m</b></div>
      <div><span>Speed</span><b id="flySpd">0.0 m/s</b></div>
      <div><span>Climb</span><b id="flyVs">0.0 m/s</b></div>
      <div><span>Heading</span><b id="flyHdg">000°</b></div>
    </div>
    <div class="fly-buttons">
      <button type="button" data-fly="arm">Take off</button>
      <button type="button" data-fly="hold">Hold</button>
      <button type="button" data-fly="land">Land</button>
      <button type="button" data-fly="camera">Camera</button>
    </div>
    <details class="fly-keys" open>
      <summary>Keyboard</summary>
      <dl>
        <dt>W / S</dt><dd>climb / descend</dd>
        <dt>A / D</dt><dd>turn left / right</dd>
        <dt>Arrows</dt><dd>fly forward, back, sideways</dd>
        <dt>Space (hold)</dt><dd>take off</dd>
        <dt>H · G</dt><dd>hold · land</dd>
        <dt>C</dt><dd>camera: chase, FPV, orbit, map</dd>
        <dt>Q / E</dt><dd>slower / faster</dd>
        <dt>R</dt><dd>back to the launch pad</dd>
      </dl>
    </details>
    <p id="flyTouchNote" class="fly-note" hidden>Touch sticks and gamepads arrive in the next update. For now, fly with a keyboard.</p>
    <button type="button" class="fly-exit" data-fly="exit">Back to recorded flights</button>`;
  document.querySelector('.overlay').appendChild(panel);
  const el = id => document.getElementById(id);
  const countPicker = el('flyCount');
  const pilotPicker = el('flyPilot');
  const fleetStatus = el('flyFleetStatus');
  countPicker.addEventListener('change', () => resizeFleet(Number(countPicker.value)));
  pilotPicker.addEventListener('change', () => selectPilot(fleet[Number(pilotPicker.value)]));
  if (IS_MOBILE) el('flyTouchNote').hidden = false;
  const searchPlan = el('searchPlan');
  const searchMap = el('searchMap');
  const searchCtx = searchMap.getContext('2d');
  const boundInputs = [...el('searchBounds').querySelectorAll('input')];
  const searchButtons = Object.fromEntries(
    [...searchPlan.querySelectorAll('button')].map(button => [button.dataset.fly, button])
  );
  const searchRoster = el('searchRoster');
  let rosterSnapshot = '';
  searchPlan.addEventListener('toggle', () => updateSearchPanel());
  for (const input of boundInputs) {
    input.addEventListener('input', () => {
      searchArea[input.dataset.bound] = input.valueAsNumber;
      planSearch();
    });
  }
  searchMap.addEventListener('pointerdown', event => {
    if (el('searchBounds').disabled || event.button !== 0) return;
    dragStart = mapPoint(event);
    searchMap.setPointerCapture(event.pointerId);
  });
  searchMap.addEventListener('pointermove', event => {
    if (!dragStart || el('searchBounds').disabled) return;
    const point = mapPoint(event);
    updateArea({
      nMin: Math.min(dragStart.north, point.north),
      nMax: Math.max(dragStart.north, point.north),
      eMin: Math.min(dragStart.east, point.east),
      eMax: Math.max(dragStart.east, point.east),
    });
  });
  searchMap.addEventListener('lostpointercapture', () => { dragStart = null; });


  panel.addEventListener('click', e => {
    const btn = e.target.closest('[data-fly]');
    if (!btn || (!pilot && btn.dataset.fly !== 'exit')) return;
    btn.blur();
    const what = btn.dataset.fly;
    if (what === 'exit') exit();
    else if (searchActions[what]) searchActions[what]();
    else if (what === 'arm') takeOff();
    else act(what);
  });

  function searchLocked() {
    return searchPhase === 'running' || searchPhase === 'paused';
  }

  function nextLane(entry) {
    return searchLanes.find(lane => lane.drone === entry.index && lane.phase !== 'complete');
  }

  function planSearch() {
    searchPhase = 'plan';
    searchLanes = planSearchLanes(searchArea, fleet.length);
    updateSearchPanel();
  }

  function updateArea(area) {
    searchArea = area;
    for (const input of boundInputs) input.value = searchArea[input.dataset.bound];
    planSearch();
  }

  function mapPoint(event) {
    const rect = searchMap.getBoundingClientRect();
    const { nMin, nMax, eMin, eMax } = FLEET_SEARCH_AREA;
    const fraction = value => Math.max(0, Math.min(1, value));
    const north = nMax - fraction((event.clientY - rect.top) / rect.height) * (nMax - nMin);
    const east = eMin + fraction((event.clientX - rect.left) / rect.width) * (eMax - eMin);
    return { north: Math.round(north * 10) / 10, east: Math.round(east * 10) / 10 };
  }

  function drawSearchMap() {
    const { width, height } = searchMap;
    const bounds = FLEET_SEARCH_AREA;
    const x = east => (east - bounds.eMin) / (bounds.eMax - bounds.eMin) * width;
    const y = north => (bounds.nMax - north) / (bounds.nMax - bounds.nMin) * height;
    searchCtx.fillStyle = '#0b181c';
    searchCtx.fillRect(0, 0, width, height);
    if (Object.values(searchArea).every(Number.isFinite)) {
      searchCtx.fillStyle = '#1b383c';
      searchCtx.fillRect(x(searchArea.eMin), y(searchArea.nMax),
        x(searchArea.eMax) - x(searchArea.eMin), y(searchArea.nMin) - y(searchArea.nMax));
    }
    for (const lane of searchLanes) {
      searchCtx.strokeStyle = searchColors[lane.drone] ?? '#c1c7c8';
      searchCtx.setLineDash(lane.drone === null ? [3, 3] : []);
      searchCtx.lineWidth = lane.phase === 'complete' ? 4 : 2;
      searchCtx.beginPath();
      searchCtx.moveTo(x(lane.east), y(lane.nMin));
      searchCtx.lineTo(x(lane.east), y(lane.nMax));
      searchCtx.stroke();
    }
    searchCtx.setLineDash([]);
    searchCtx.font = 'bold 10px monospace';
    searchCtx.fillStyle = '#e6f4ef';
    searchCtx.fillText('N', width - 13, 13);
    for (const entry of fleet) {
      const { east, north } = entry.state;
      if (x(east) < 0 || x(east) > width || y(north) < 0 || y(north) > height) continue;
      searchCtx.fillStyle = searchColors[entry.index];
      searchCtx.beginPath();
      searchCtx.arc(x(east), y(north), entry === pilot ? 4 : 3, 0, Math.PI * 2);
      searchCtx.fill();
    }
  }

  function updateSearchPanel() {
    const locked = searchLocked();
    const airborne = fleet.some(entry => entry.state.mode !== 'DISARMED');
    countPicker.disabled = !pilot || locked;
    if (!searchPlan.open) return;

    const covered = searchLanes.filter(lane => lane.phase === 'complete').length;
    const open = searchLanes.filter(lane => lane.drone === null).length;
    el('searchBounds').disabled = !pilot || locked;
    searchButtons['search-start'].disabled = locked || airborne || !searchLanes.length;
    searchButtons['search-hold'].disabled = !airborne;
    searchButtons['search-resume'].disabled = searchPhase !== 'paused';
    searchButtons['search-land'].disabled = !airborne;
    searchButtons['search-manual'].disabled = !locked || !pilot || !nextLane(pilot);
    searchButtons['search-assign'].disabled = !locked || !open || !pilot || pilot.state.mode === 'LAND';
    const phaseText = {
      plan: searchLanes.length ? 'Ready to plan' : 'Choose a valid area inside the corridor.',
      running: 'Searching', paused: 'Search on hold',
      complete: 'Search complete', stopped: 'Search ended',
    };
    setText(el('searchStatus'), searchPhase === 'plan' && searchLanes.length
      ? (airborne ? 'Land all drones before starting.' : `${searchLanes.length} lanes ready`)
      : `${phaseText[searchPhase]}${searchPhase === 'plan' ? '' : ` · ${covered}/${searchLanes.length} lanes`}${open ? ` · ${open} unassigned` : ''}`);
    el('searchProgress').max = searchLanes.length || 1;
    el('searchProgress').value = covered;
    const roster = fleet.map(entry => {
      const owned = searchLanes.filter(lane => lane.drone === entry.index);
      return [entry.index, entry.state.mode, owned.filter(lane => lane.phase === 'complete').length, owned.length];
    });
    const signature = JSON.stringify(roster);
    if (signature !== rosterSnapshot) {
      rosterSnapshot = signature;
      searchRoster.replaceChildren(...roster.map(([index, mode, done, total]) => {
        const row = document.createElement('li');
        const name = document.createElement('span');
        name.textContent = `Drone ${index + 1}`;
        name.style.color = searchColors[index];
        const status = document.createElement('span');
        status.textContent = `${mode === 'POSCTL' ? 'POSITION' : mode} · ${done}/${total} lanes`;
        row.append(name, status);
        return row;
      }));
    }
    drawSearchMap();
  }

  function hold(entry) {
    if (entry.state.mode !== 'LAND') entry.state = requestMode(entry.state, 'HOLD');
  }

  function takeControl() {
    if (!searchLocked() || !releaseSearchLanes(searchLanes, pilot.index)) return;
    hold(pilot);
    clearInputs();
    updateSearchPanel();
  }

  const searchActions = {
    'search-start': () => {
      searchLanes = planSearchLanes(searchArea, fleet.length);
      if (!searchLanes.length || fleet.some(entry => entry.state.mode !== 'DISARMED')) return;
      clearInputs();
      searchPhase = 'running';
      viewMode = VIEW_MAP;
      applyViewMode();
      updateSearchPanel();
    },
    'search-hold': () => {
      clearInputs();
      if (searchPhase === 'running') searchPhase = 'paused';
      fleet.forEach(hold);
      updateSearchPanel();
    },
    'search-resume': () => {
      if (searchPhase !== 'paused') return;
      clearInputs();
      searchPhase = 'running';
      updateSearchPanel();
    },
    'search-land': () => {
      clearInputs();
      if (searchLocked()) searchPhase = 'stopped';
      fleet.forEach(entry => { entry.state = requestMode(entry.state, 'LAND'); });
      updateSearchPanel();
    },
    'search-manual': takeControl,
    'search-assign': () => {
      if (!searchLocked() || pilot.state.mode === 'LAND') return;
      if (assignSearchLanes(searchLanes, pilot.index)) clearInputs();
      updateSearchPanel();
    },
  };

  function stepSearch(entry, lane, world) {
    const altitude = searchAltitude(entry.index);
    if (entry.state.mode === 'DISARMED') entry.state = requestMode(entry.state, 'TAKEOFF');
    if (entry.state.mode === 'HOLD') entry.state = requestMode(entry.state, 'POSCTL');
    const input = searchGuidance(entry.state, lane, altitude);
    const result = stepFlight(entry.state, input, SUBSTEP, world);
    entry.state = result.state;
    if (result.events.some(event => event.type === 'contact' || event.type === 'fence')) {
      releaseSearchLanes(searchLanes, entry.index);
      hold(entry);
      if (entry === pilot) clearInputs();
      say(`<strong>DRONE ${entry.index + 1} HOLD</strong> → review its open lanes`);
      return;
    }
    advanceSearchLane(entry.state, lane, altitude);
    if (!nextLane(entry)) hold(entry);
  }

  // ---- helpers ---------------------------------------------------------------
  function say(text) {
    message = text;
    messageUntil = performance.now() + MESSAGE_MS;
    hud.decision.innerHTML = text;
    hud.decision.classList.add('active');
  }

  function clearInputs() {
    held.clear();
    sticks = neutralSticks;
    armHeld = 0;
    armStartedAt = 0;
  }

  function resetToPad() {
    pilot.state = createManualFlightDrone(COURSE_PADS.launch, pilot.index);
    clearInputs();
    placeDrone(pilot);
  }

  function selectPilot(next) {
    if (pilot === next) return;
    if (pilot) {
      if (!searchLocked() || !nextLane(pilot)) hold(pilot);
      // Keep FPV and the scene's camera bindings on the shared pilot model.
      pilot.model = next.model;
      placeDrone(pilot);
    }
    next.model = drone;
    pilot = next;
    pilotPicker.value = String(pilot.index);
    clearInputs();
    lastContact = '';
    placeDrone(pilot);
    updateChaseCamera(true);
    controls.target.copy(drone.position);
    updatePanel(performance.now(), true);
    updateSearchPanel();
  }

  function removeDrone(entry) {
    if (entry.model !== drone) scene.remove(entry.model);
    scene.remove(entry.label);
    entry.label.material.map.dispose();
    entry.label.material.dispose();
  }

  function resizeFleet(count) {
    const removed = fleet.slice(count);
    if (removed.some(entry => entry.state.mode !== 'DISARMED')) {
      countPicker.value = String(fleet.length);
      fleetStatus.textContent = 'Land the drones you want to remove first.';
      fleetStatus.hidden = false;
      return;
    }
    fleetStatus.hidden = true;
    if (removed.includes(pilot)) selectPilot(fleet[0]);
    fleet.splice(count).forEach(removeDrone);
    while (fleet.length < count) {
      const index = fleet.length;
      const model = index === 0 ? drone : new THREE.Group();
      if (index > 0) {
        for (const child of drone.children) {
          if (child.isMesh) model.add(child.clone());
        }
        scene.add(model);
      }
      const label = makeLabelSprite(`DRONE ${index + 1}`, null, null, 1.7, .42);
      label.visible = false;
      scene.add(label);
      const entry = { index, model, label, state: createManualFlightDrone(COURSE_PADS.launch, index) };
      fleet.push(entry);
      placeDrone(entry);
    }
    pilotPicker.replaceChildren(...fleet.map(entry => new Option(`Drone ${entry.index + 1}`, entry.index)));
    if (!pilot) selectPilot(fleet[0]);
    pilotPicker.value = String(pilot.index);
    pilotPicker.disabled = fleet.length === 1;
    if (!searchLocked()) planSearch();
  }

  function takeOff() {
    if ((searchLocked() && nextLane(pilot)) || pilot.state.mode !== 'DISARMED') return;
    pilot.state = requestMode(pilot.state, 'TAKEOFF');
    say('<strong>TAKING OFF</strong> → climbing to 2.5 m, then the sticks are yours');
  }

  function act(action) {
    if (searchLocked() && nextLane(pilot)) {
      if (action === 'hold' || action === 'land') takeControl();
      else if (action !== 'camera') return;
    }
    if (action === 'camera') { cycleView(); return; }
    if (action === 'slower' || action === 'faster') {
      presetIndex = Math.max(0, Math.min(SPEED_PRESETS.length - 1, presetIndex + (action === 'faster' ? 1 : -1)));
      say(`Speed: <strong>${SPEED_PRESETS[presetIndex].name.toUpperCase()}</strong>`);
      return;
    }
    if (action === 'reset') {
      resetToPad();
      say('<strong>RESET</strong> → back on the launch pad');
      return;
    }
    if (action === 'hold' && pilot.state.mode !== 'DISARMED') {
      pilot.state = requestMode(pilot.state, 'HOLD');
      say('<strong>HOLD</strong> → hovering in place; move a stick to take over');
    }
    if (action === 'land' && pilot.state.mode !== 'DISARMED') {
      pilot.state = requestMode(pilot.state, 'LAND');
      say('<strong>LANDING</strong> → descending at 0.7 m/s');
    }
  }

  function placeDrone({ state, model, label }) {
    model.position.copy(toWorld(state.north, state.east, -state.alt));
    model.rotation.set(-state.pitch, Math.PI - state.yaw, -state.roll, 'YXZ');
    label.position.copy(model.position);
    label.position.y += .75;
    label.visible = fleet.length > 1 && model !== drone;
  }

  function updateChaseCamera(snap) {
    const back = 4.5, up = 1.8;
    const c = Math.cos(pilot.state.yaw), s = Math.sin(pilot.state.yaw);
    const want = toWorld(pilot.state.north - back * c, pilot.state.east - back * s, -(pilot.state.alt + up));
    if (snap) chaseCam.position.copy(want);
    else chaseCam.position.lerp(want, 0.12);
    const look = toWorld(pilot.state.north + 4 * c, pilot.state.east + 4 * s, -(pilot.state.alt + 0.6));
    chaseCam.lookAt(look);
  }

  function updatePanel(now, force = false) {
    if (!force && now - lastPanel < PANEL_INTERVAL_MS) return;
    lastPanel = now;
    const modeNames = { DISARMED: 'DISARMED', TAKEOFF: 'TAKEOFF', POSCTL: 'POSITION', HOLD: 'HOLD', LAND: 'LAND' };
    const m = el('flyMode');
    setText(m, modeNames[pilot.state.mode]);
    m.dataset.mode = pilot.state.mode;
    setText(el('flyPreset'), SPEED_PRESETS[presetIndex].name);
    setText(el('flyAlt'), pilot.state.alt.toFixed(1) + ' m');
    setText(el('flySpd'), Math.hypot(pilot.state.vn, pilot.state.ve).toFixed(1) + ' m/s');
    setText(el('flyVs'), pilot.state.vu.toFixed(1) + ' m/s');
    const hdg = ((pilot.state.yaw * 180 / Math.PI) % 360 + 360) % 360;
    setText(el('flyHdg'), String(Math.round(hdg) % 360).padStart(3, '0') + '°');
    const disarmed = pilot.state.mode === 'DISARMED';
    el('flyArmWrap').hidden = !disarmed;
    el('flyArm').style.width = Math.min(100, armHeld / ARM_HOLD_S * 100) + '%';
    if (now > messageUntil && message) {
      message = '';
      hud.decision.classList.remove('active');
      hud.decision.innerHTML = disarmed
        ? 'Manual flight <strong>— hold Space to take off</strong>'
        : 'Manual flight <strong>— you have the controls</strong>';
    }
  }

  // ---- keyboard ---------------------------------------------------------------
  function typingTarget(e) {
    const t = e.target;
    return t && (t.tagName === 'INPUT' || t.tagName === 'SELECT' || t.tagName === 'TEXTAREA' || t.isContentEditable);
  }

  window.addEventListener('keydown', e => {
    if (!pilot || !active || typingTarget(e) || !isFlightKey(e.code)) return;
    e.preventDefault();
    if (e.repeat) return;
    if (!searchLocked() || !nextLane(pilot)) held.add(e.code);
    const action = actionForKey(e.code);
    if (action && action !== 'arm') act(action);
  });
  window.addEventListener('keyup', e => {
    if (!active || typingTarget(e) || !isFlightKey(e.code)) return;
    e.preventDefault();
    held.delete(e.code);
  });
  // Losing focus means the pilot can no longer release a key we would see:
  // drop every held key and hover in place.
  window.addEventListener('blur', () => {
    if (!active || !pilot) return;
    clearInputs();
    if ((!searchLocked() || !nextLane(pilot)) && pilot.state.mode === 'POSCTL') {
      pilot.state = requestMode(pilot.state, 'HOLD');
      say('<strong>HOLD</strong> → window lost focus');
    }
  });

  // ---- lifecycle ---------------------------------------------------------------
  function cycleView() {
    const i = VIEWS.indexOf(viewMode);
    viewMode = VIEWS[(i + 1) % VIEWS.length];
    if (viewMode === 'chase') updateChaseCamera(true);
    applyViewMode();
  }

  // The header pill says what the viewer is looking at; in fly mode that is
  // the browser model, not recorded telemetry.
  const livePill = document.querySelector('.live-pill');
  const livePillHtml = livePill ? livePill.innerHTML : '';
  function setSourceLabel(fly) {
    if (!livePill) return;
    livePill.innerHTML = fly ? '<i></i> sim · manual flight' : livePillHtml;
    livePill.classList.toggle('sim', fly);
  }

  function start() {
    playing = false;
    setCourseGeometry(OBSTACLES);
    if (trailLine) trailLine.visible = false;
    if (fusionLine) fusionLine.visible = false;
    lidarGroup.visible = false;
    fenceBox.visible = true;
    resizeFleet(Number(countPicker.value));
    updateArea({ ...FLEET_SEARCH_AREA });
    viewMode = 'chase';
    updateChaseCamera(true);
    controls.target.copy(drone.position);
    applyViewMode();
    say('Manual flight <strong>— hold Space to take off</strong>');
    if (!animating) { animating = true; animate(); }
  }

  function enter() {
    active = true;
    flightStarted = true;
    introShowing = false;
    storyModeActive = false;
    missionPicker.hidden = true;
    missionPickerBtn.setAttribute('aria-expanded', 'false');
    document.body.classList.remove('menu-open', 'hud-open');
    document.body.classList.add('fly-mode');
    setSourceLabel(true);
    el('storyPanel').hidden = true;
    el('storyResume').hidden = true;
    hud.decision.style.display = '';
    panel.hidden = false;
    // Fly on the single-vehicle obstacle course. A swarm recording loads a
    // second drone model, so swap to the course first.
    const course = MISSIONS.find(m => m.id === 'clean');
    if (swarmReplay || !rows.length || missionSelect.value !== 'clean') {
      loadMission(course, () => { if (active) start(); });
    } else {
      start();
    }
  }

  // Leave fly mode without opening the mission picker: used when a recorded
  // mission is launched from the header's Missions menu mid-flight.
  function leave() {
    if (!active) return;
    active = false;
    clearInputs();
    fleet.splice(0).forEach(removeDrone);
    pilot = null;
    acc = 0;
    searchPhase = 'plan';
    searchLanes = [];
    searchPlan.open = false;
    countPicker.disabled = true;
    pilotPicker.disabled = true;
    document.body.classList.remove('fly-mode');
    setSourceLabel(false);
    panel.hidden = true;
    hud.decision.classList.remove('active');
    if (trailLine) trailLine.visible = true;
    if (fusionLine) fusionLine.visible = true;
    lidarGroup.visible = hud.toggleLidar.checked;
    fenceBox.visible = el('toggleFence').checked;
    viewMode = IS_MOBILE ? VIEW_MAP : VIEW_ORBIT;
    applyViewMode();
  }

  function exit() {
    leave();
    updateFrame(0, true);
    openMissionPicker();
  }

  function tick(dt) {
    if (!pilot) return;
    const now = performance.now();
    // The mission menu is open over the flight: hover and ignore the keys.
    if (!missionPicker.hidden) {
      clearInputs();
      if ((!searchLocked() || !nextLane(pilot)) && pilot.state.mode === 'POSCTL') hold(pilot);
    }
    // The arm hold runs on the wall clock so a slow frame rate cannot
    // stretch it, and a dropped keyup cannot leave it half-armed.
    const manualPilot = !searchLocked() || !nextLane(pilot);
    if (manualPilot && held.has('Space') && pilot.state.mode === 'DISARMED') {
      if (!armStartedAt) armStartedAt = now;
      armHeld = (now - armStartedAt) / 1000;
      if (armHeld >= ARM_HOLD_S) { armHeld = 0; armStartedAt = 0; takeOff(); }
    } else {
      armHeld = 0;
      armStartedAt = 0;
    }
    sticks = rampSticks(sticks, sticksFromKeys(held), dt);
    if (manualPilot) pilot.state = applyStickOverride(pilot.state, sticks);
    const world = { obstacles: activeObstacles, fence: FENCE };
    const opts = { scale: SPEED_PRESETS[presetIndex].scale };
    acc += dt;
    while (acc >= SUBSTEP) {
      acc -= SUBSTEP;
      for (const entry of fleet) {
        const lane = nextLane(entry);
        if (searchPhase === 'running' && lane) {
          stepSearch(entry, lane, world);
          continue;
        }
        if (entry.state.mode === 'DISARMED') continue;
        const input = entry === pilot && manualPilot ? sticks : neutralSticks;
        const result = stepFlight(entry.state, input, SUBSTEP, world, opts);
        entry.state = result.state;
        if (entry !== pilot) continue;
        for (const event of result.events) {
          if (event.type === 'contact' && event.name !== lastContact) {
            lastContact = event.name;
            say(`<strong>CONTACT ${event.name}</strong> → the airframe touched the obstacle`);
          } else if (event.type === 'fence' && now > messageUntil) {
            say('<strong>GEOFENCE</strong> → stopped at the boundary');
          } else if (event.type === 'landed') {
            say('<strong>LANDED</strong> → disarmed; hold Space to fly again');
          }
        }
      }
      if (searchPhase === 'running' && searchLanes.every(lane => lane.phase === 'complete')) {
        searchPhase = 'complete';
      }
    }
    if (!message) lastContact = '';
    fleet.forEach(placeDrone);
    if (viewMode === 'chase') updateChaseCamera(false);
    if (viewMode === 'orbit') controls.target.lerp(drone.position, 0.1);
    if (now - lastPanel >= PANEL_INTERVAL_MS) updateSearchPanel();
    updatePanel(now);
  }

  window.addEventListener('resize', () => {
    chaseCam.aspect = innerWidth / innerHeight;
    chaseCam.updateProjectionMatrix();
  });

  return {
    get active() { return active; },
    get state() { return pilot?.state ?? null; },
    camera: chaseCam,
    enter, exit, leave, tick, cycleView,
  };
})();
