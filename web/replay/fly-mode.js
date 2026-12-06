// Fly mode: manual flight of one drone on the obstacle course, driven by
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

  let active = false;
  let state = null;
  let sticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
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
    <div class="fly-badge" title="jMAVSim quadcopter physics with a PX4-style controller, running in your browser. Not PX4 and not flight evidence.">SIM · jMAVSim physics</div>
    <div class="fly-mode-row"><span id="flyMode" class="fly-mode">DISARMED</span><span id="flyPreset" class="fly-preset">normal</span></div>
    <div class="fly-arm" id="flyArmWrap"><div id="flyArm" class="fly-arm-bar"></div><span id="flyArmText">Hold Space to take off</span></div>
    <div class="fly-grid">
      <div><span>Altitude</span><b id="flyAlt">0.0 m</b></div>
      <div><span>Speed</span><b id="flySpd">0.0 m/s</b></div>
      <div><span>Climb</span><b id="flyVs">0.0 m/s</b></div>
      <div><span>Heading</span><b id="flyHdg">000°</b></div>
    </div>
    <div class="fly-motors" title="Motor outputs, PX4 quad X order: 1 front-right, 2 rear-left, 3 front-left, 4 rear-right">
      <span>Motors</span>
      <i><b id="flyM1"></b><em>1</em></i><i><b id="flyM2"></b><em>2</em></i><i><b id="flyM3"></b><em>3</em></i><i><b id="flyM4"></b><em>4</em></i>
    </div>
    <div class="fly-qgc" id="flyQgc" data-status="off">
      <span id="flyQgcText"><b>QGroundControl</b> · not connected</span>
      <button type="button" data-fly="qgc" id="flyQgcBtn">Connect QGC</button>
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
  if (IS_MOBILE) el('flyTouchNote').hidden = false;

  panel.addEventListener('click', e => {
    const btn = e.target.closest('[data-fly]');
    if (!btn) return;
    btn.blur();
    const what = btn.dataset.fly;
    if (what === 'exit') exit();
    else if (what === 'qgc') toggleQgc();
    else if (what === 'arm') takeOff();
    else act(what);
  });

  // ---- helpers ---------------------------------------------------------------
  function say(text) {
    message = text;
    messageUntil = performance.now() + MESSAGE_MS;
    hud.decision.innerHTML = text;
    hud.decision.classList.add('active');
  }

  function resetToPad() {
    const pad = COURSE_PADS.launch;
    state = createDroneState({ north: pad.north, east: pad.east, yaw: 0 });
    sticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
    acc = 0;
    armHeld = 0;
    placeDrone();
  }

  function takeOff() {
    if (state.mode !== 'DISARMED') return;
    state = requestMode(state, 'TAKEOFF');
    say(`<strong>TAKING OFF</strong> → climbing to ${limits().takeoffAltitude} m, then the sticks are yours`);
  }

  // ---- QGroundControl (qgc-link.js + qgc-bridge/bridge.js) -------------------
  function limits() {
    return { ...FLIGHT_LIMITS, ...QgcLink.limits };
  }

  const QGC_TEXT = {
    off: '<b>QGroundControl</b> · not connected',
    connecting: '<b>QGroundControl</b> · connecting to the bridge…',
    failed: '<b>QGroundControl</b> · no bridge. Run <code>npm run qgc-bridge</code> in web/replay',
    bridge: '<b>Bridge connected</b> · waiting for QGroundControl on UDP 14550',
    gcs: '<b>QGroundControl connected</b> · it sees this drone and can fly it',
  };
  function showQgc(status) {
    el('flyQgc').dataset.status = status;
    el('flyQgcText').innerHTML = QGC_TEXT[status] || QGC_TEXT.off;
    el('flyQgcBtn').textContent = status === 'off' || status === 'failed' ? 'Connect QGC' : 'Disconnect';
    if (status === 'gcs') say('<strong>QGROUNDCONTROL</strong> → connected; it can arm, take off, land and fly this SIM drone');
  }
  function toggleQgc() {
    if (QgcLink.status === 'off' || QgcLink.status === 'failed') QgcLink.connect();
    else QgcLink.disconnect();
  }
  QgcLink.on('status', showQgc);
  QgcLink.on('command', action => {
    if (!active || !state) return;
    if (action === 'takeoff') takeOff();
    else if (action === 'land' || action === 'hold') act(action);
    else if (action === 'posctl' && state.mode !== 'DISARMED') state = requestMode(state, 'POSCTL');
    else if (action === 'disarm') state = requestMode(state, 'DISARMED');
  });
  if (/[?&]qgc=1\b/.test(location.search)) QgcLink.connect();

  function act(action) {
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
    if (action === 'hold' && state.mode !== 'DISARMED') {
      state = requestMode(state, 'HOLD');
      say('<strong>HOLD</strong> → hovering in place; move a stick to take over');
    }
    if (action === 'land' && state.mode !== 'DISARMED') {
      state = requestMode(state, 'LAND');
      say('<strong>LANDING</strong> → descending at 0.7 m/s');
    }
  }

  function placeDrone() {
    drone.position.copy(toWorld(state.north, state.east, -state.alt));
    drone.rotation.set(-state.pitch, Math.PI - state.yaw, -state.roll, 'YXZ');
  }

  function updateChaseCamera(snap) {
    const back = 4.5, up = 1.8;
    const c = Math.cos(state.yaw), s = Math.sin(state.yaw);
    const want = toWorld(state.north - back * c, state.east - back * s, -(state.alt + up));
    if (snap) chaseCam.position.copy(want);
    else chaseCam.position.lerp(want, 0.12);
    const look = toWorld(state.north + 4 * c, state.east + 4 * s, -(state.alt + 0.6));
    chaseCam.lookAt(look);
  }

  function updatePanel(now) {
    if (now - lastPanel < PANEL_INTERVAL_MS) return;
    lastPanel = now;
    const modeNames = { DISARMED: 'DISARMED', TAKEOFF: 'TAKEOFF', POSCTL: 'POSITION', HOLD: 'HOLD', LAND: 'LAND' };
    const m = el('flyMode');
    setText(m, modeNames[state.mode]);
    m.dataset.mode = state.mode;
    setText(el('flyPreset'), SPEED_PRESETS[presetIndex].name);
    setText(el('flyAlt'), state.alt.toFixed(1) + ' m');
    setText(el('flySpd'), Math.hypot(state.vn, state.ve).toFixed(1) + ' m/s');
    setText(el('flyVs'), state.vu.toFixed(1) + ' m/s');
    const hdg = ((state.yaw * 180 / Math.PI) % 360 + 360) % 360;
    setText(el('flyHdg'), String(Math.round(hdg) % 360).padStart(3, '0') + '°');
    state.rotors.forEach((r, i) => { el('flyM' + (i + 1)).style.height = Math.round(r * 100) + '%'; });
    const disarmed = state.mode === 'DISARMED';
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
    if (!active || typingTarget(e) || !isFlightKey(e.code)) return;
    e.preventDefault();
    if (e.repeat) return;
    held.add(e.code);
    const action = actionForKey(e.code);
    if (action && action !== 'arm') act(action);
  });
  window.addEventListener('keyup', e => {
    if (!active || !isFlightKey(e.code)) return;
    e.preventDefault();
    held.delete(e.code);
  });
  // Losing focus means the pilot can no longer release a key we would see:
  // drop every held key and hover in place.
  window.addEventListener('blur', () => {
    if (!active) return;
    held.clear();
    // Centre the sticks too: ramping them back would leave them past the
    // override threshold for several frames and undo the HOLD below.
    sticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
    armHeld = 0;
    if (state && state.mode === 'POSCTL') {
      state = requestMode(state, 'HOLD');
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
    waypointObjects.forEach(o => { o.visible = false; });
    resetToPad();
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
    held.clear();
    sticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
    document.body.classList.remove('fly-mode');
    setSourceLabel(false);
    panel.hidden = true;
    hud.decision.classList.remove('active');
    if (trailLine) trailLine.visible = true;
    if (fusionLine) fusionLine.visible = true;
    lidarGroup.visible = hud.toggleLidar.checked;
    fenceBox.visible = el('toggleFence').checked;
    waypointObjects.forEach(o => { o.visible = true; });
    viewMode = IS_MOBILE ? VIEW_MAP : VIEW_ORBIT;
    applyViewMode();
  }

  function exit() {
    leave();
    updateFrame(0, true);
    openMissionPicker();
  }

  function tick(dt) {
    if (!state) return;
    const now = performance.now();
    // The mission menu is open over the flight: hover and ignore the keys.
    if (!missionPicker.hidden) {
      held.clear();
      sticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
      if (state.mode === 'POSCTL') state = requestMode(state, 'HOLD');
    }
    // The arm hold runs on the wall clock so a slow frame rate cannot
    // stretch it, and a dropped keyup cannot leave it half-armed.
    if (held.has('Space') && state.mode === 'DISARMED') {
      if (!armStartedAt) armStartedAt = now;
      armHeld = (now - armStartedAt) / 1000;
      if (armHeld >= ARM_HOLD_S) { armHeld = 0; armStartedAt = 0; takeOff(); }
    } else {
      armHeld = 0;
      armStartedAt = 0;
    }
    // Keyboard first; QGC's joystick when no flight key is held.
    const keyTarget = sticksFromKeys(held);
    const qgcSticks = QgcLink.currentSticks(now);
    if (qgcSticks && !sticksActive(keyTarget, 0)) sticks = qgcSticks;
    else sticks = rampSticks(sticks, keyTarget, dt);
    state = applyStickOverride(state, sticks);
    const world = { obstacles: activeObstacles, fence: FENCE };
    const opts = { scale: SPEED_PRESETS[presetIndex].scale, limits: limits() };
    acc += dt;
    while (acc >= SUBSTEP) {
      acc -= SUBSTEP;
      const r = stepFlight(state, sticks, SUBSTEP, world, opts);
      state = r.state;
      for (const ev of r.events) {
        if (ev.type === 'contact' && ev.name !== lastContact) {
          lastContact = ev.name;
          say(`<strong>CONTACT ${ev.name}</strong> → the airframe touched the obstacle`);
        } else if (ev.type === 'fence' && now > messageUntil) {
          say('<strong>GEOFENCE</strong> → stopped at the boundary');
        } else if (ev.type === 'landed') {
          say('<strong>LANDED</strong> → disarmed; hold Space to fly again');
        }
      }
    }
    if (!message) lastContact = '';
    placeDrone();
    if (viewMode === 'chase') updateChaseCamera(false);
    if (viewMode === 'orbit') controls.target.lerp(drone.position, 0.1);
    updatePanel(now);
    QgcLink.publish(state, now);
  }

  window.addEventListener('resize', () => {
    chaseCam.aspect = innerWidth / innerHeight;
    chaseCam.updateProjectionMatrix();
  });

  return {
    get active() { return active; },
    get state() { return state; },
    camera: chaseCam,
    enter, exit, leave, tick, cycleView,
  };
})();
