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
  const VIEWS = ['chase', 'cam', 'orbit', 'table', 'map'];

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
    <div class="fly-sticks" title="Live stick positions (RC Mode 2)">
      <div><i id="flyStickL"></i></div><span>Sticks</span><div><i id="flyStickR"></i></div>
    </div>
    <div class="fly-world">
      <div class="fly-world-pick" role="group" aria-label="World">
        <button type="button" data-world="course" class="on">Course</button>
        <button type="button" data-world="maze">Maze</button>
        <button type="button" data-world="forest">Forest</button>
      </div>
      <div class="fly-world-row">
        <button type="button" data-fly="fog" id="flyFogBtn">Fog of war <kbd>F</kbd></button>
        <button type="button" data-fly="newworld" id="flyNewBtn">New map <kbd>N</kbd></button>
      </div>
      <div class="fly-explored"><span>Explored</span><i><b id="flyExploredBar"></b></i><em id="flyExplored">—</em></div>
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
    <div class="fly-keys">
      <div class="fly-mini"><kbd>W</kbd><kbd>S</kbd> up/down <kbd>A</kbd><kbd>D</kbd> turn</div>
      <div class="fly-mini"><kbd>↑</kbd><kbd>↓</kbd><kbd>←</kbd><kbd>→</kbd> fly <kbd>G</kbd> land</div>
      <div class="fly-mini"><kbd>Click</kbd> fly there <kbd>Shift</kbd>+click route <kbd>T</kbd> tabletop</div>
      <button type="button" data-fly="guide" class="fly-guide-btn">Flying controls guide <kbd>?</kbd></button>
    </div>
    <p id="flyTouchNote" class="fly-note" hidden>Touch sticks and gamepads arrive in the next update. For now, fly with a keyboard.</p>
    <button type="button" class="fly-exit" data-fly="exit">Back to recorded flights</button>`;
  document.querySelector('.overlay').appendChild(panel);
  const el = id => document.getElementById(id);
  if (IS_MOBILE) el('flyTouchNote').hidden = false;

  panel.addEventListener('click', e => {
    const w = e.target.closest('[data-world]');
    if (w) { w.blur(); loadWorld(w.dataset.world); return; }
    const btn = e.target.closest('[data-fly]');
    if (!btn) return;
    btn.blur();
    const what = btn.dataset.fly;
    if (what === 'exit') exit();
    else if (what === 'qgc') toggleQgc();
    else if (what === 'guide') openGuide();
    else if (what === 'arm') takeOff();
    else act(what);
  });

  // ---- flying controls guide ---------------------------------------------------
  // A keyboard map shown the first time someone flies, and on ? or the
  // panel's guide button after that.
  const GUIDE_SEEN_KEY = 'flightDeck.guideSeen';
  const guide = document.createElement('div');
  guide.id = 'flyGuide';
  guide.className = 'fly-guide';
  guide.hidden = true;
  guide.setAttribute('role', 'dialog');
  guide.setAttribute('aria-modal', 'true');
  guide.setAttribute('aria-labelledby', 'flyGuideTitle');
  guide.innerHTML = `
    <div class="fly-guide-card">
      <p class="mission-kicker">Flight school · keyboard = RC transmitter (Mode 2)</p>
      <h2 id="flyGuideTitle">How to fly</h2>
      <div class="fly-guide-sticks">
        <section>
          <h3>Left stick</h3>
          <div class="keys-cross">
            <kbd class="k-up" data-code="KeyW">W</kbd><kbd class="k-left" data-code="KeyA">A</kbd><kbd class="k-down" data-code="KeyS">S</kbd><kbd class="k-right" data-code="KeyD">D</kbd>
          </div>
          <p><b>W / S</b> climb · descend<br><b>A / D</b> turn left · right (yaw)</p>
        </section>
        <section>
          <h3>Right stick</h3>
          <div class="keys-cross">
            <kbd class="k-up" data-code="ArrowUp">↑</kbd><kbd class="k-left" data-code="ArrowLeft">←</kbd><kbd class="k-down" data-code="ArrowDown">↓</kbd><kbd class="k-right" data-code="ArrowRight">→</kbd>
          </div>
          <p><b>↑ / ↓</b> fly forward · back (pitch)<br><b>← / →</b> slide left · right (roll)<br><span class="dim"><kbd data-code="KeyI">I</kbd><kbd data-code="KeyJ">J</kbd><kbd data-code="KeyK">K</kbd><kbd data-code="KeyL">L</kbd> work too</span></p>
        </section>
      </div>
      <ol class="fly-guide-steps">
        <li><kbd class="wide" data-code="Space">Space</kbd> <span><b>Hold 1 second</b> to arm and take off to 2.5 m</span></li>
        <li><kbd data-code="KeyW">W</kbd><kbd data-code="ArrowUp">↑</kbd> <span><b>Climb, then fly.</b> Let go of every key and the drone brakes and holds its position</span></li>
        <li><kbd data-code="KeyG">G</kbd> <span><b>Land</b> and disarm. <kbd data-code="KeyH">H</kbd> holds in place</span></li>
      </ol>
      <div class="fly-guide-more">
        <span><kbd class="wide">Click</kbd> the ground: the drone plans a path around obstacles, flies there and holds</span>
        <span><kbd class="wide">Shift</kbd>+<kbd class="wide">Click</kbd> add a waypoint to the route</span>
        <span><kbd data-code="KeyT">T</kbd> tabletop view of the whole course</span>
        <span><kbd data-code="KeyF">F</kbd> fog of war: the map is unknown until the drone has seen it</span>
        <span><kbd data-code="KeyN">N</kbd> new maze or forest (pick the world in the panel)</span>
        <span><kbd data-code="KeyV">V</kbd> FPV camera window</span>
        <span><kbd data-code="KeyC">C</kbd> main camera: chase · FPV · orbit · map</span>
        <span><kbd data-code="KeyQ">Q</kbd><kbd data-code="KeyE">E</kbd> slower · faster</span>
        <span><kbd data-code="KeyR">R</kbd> back to the pad</span>
        <span><kbd data-code="Slash">?</kbd> or <kbd data-code="F1">F1</kbd> this guide</span>
      </div>
      <p class="fly-guide-try">Try the keys now: they light up here, and the drone hovers until you close this guide.</p>
      <p class="fly-guide-note">The drone is a jMAVSim quadcopter with a PX4-style flight controller, simulated in your browser. Labelled SIM, never flight evidence.</p>
      <button type="button" class="primary" id="flyGuideGo">Got it, let's fly</button>
    </div>`;
  document.querySelector('.overlay').appendChild(guide);
  guide.addEventListener('click', e => { if (e.target === guide || e.target.id === 'flyGuideGo') closeGuide(); });

  function openGuide() {
    guide.hidden = false;
    held.clear();
    document.getElementById('flyGuideGo').focus();
  }
  function litKey(code, on) {
    for (const k of guide.querySelectorAll(`kbd[data-code="${code}"]`)) k.classList.toggle('lit', on);
  }
  function closeGuide() {
    for (const k of guide.querySelectorAll('kbd.lit')) k.classList.remove('lit');
    guide.hidden = true;
    try { localStorage.setItem(GUIDE_SEEN_KEY, '1'); } catch (e) { /* private mode */ }
  }
  function guideSeen() {
    try { return localStorage.getItem(GUIDE_SEEN_KEY) === '1'; } catch (e) { return false; }
  }

  // ---- FPV window ------------------------------------------------------------------
  // Picture-in-picture from the drone's own camera (fpvCamera, mounted on
  // the airframe), with a small flight HUD. Click it to swap it with the
  // main view.
  const FPV_UPTILT = 15 * Math.PI / 180;   // FPV cameras tilt up to see ahead in forward flight
  let fpvOn = true;
  let fpvStartedAt = performance.now();
  const fpv = document.createElement('div');
  fpv.id = 'flyFpv';
  fpv.className = 'fly-fpv';
  fpv.hidden = true;
  fpv.title = 'Drone camera. Click to swap with the main view (C cycles views, V hides this window)';
  fpv.innerHTML = `
    <div class="fpv-horizon" id="fpvHorizon"></div>
    <div class="fpv-cross"></div>
    <span class="fpv-tag" id="fpvTag"><i></i> FPV · CAM 0</span>
    <span class="fpv-sim">SIM</span>
    <span class="fpv-rec" id="fpvRec">REC 00:00</span>
    <span class="fpv-hdg" id="fpvHdg">HDG 000</span>
    <span class="fpv-alt" id="fpvAlt">ALT 0.0</span>
    <span class="fpv-spd" id="fpvSpd">SPD 0.0</span>
    <span class="fpv-mode" id="fpvMode">DISARMED</span>`;
  document.querySelector('.overlay').appendChild(fpv);
  fpv.addEventListener('click', () => {
    viewMode = viewMode === 'cam' ? 'chase' : 'cam';
    if (viewMode === 'chase') updateChaseCamera(true);
    applyViewMode();
  });

  function showFpv(on) {
    fpvOn = on;
    fpv.hidden = !(active && on);
  }

  // Draws the inset after the main frame. In FPV main view the inset shows
  // the chase camera instead, so the pilot always has both.
  function renderPip() {
    if (!active || !fpvOn || fpv.hidden || !state) return;
    const r = fpv.getBoundingClientRect();
    if (r.width < 2 || r.height < 2) return;
    const swap = viewMode === 'cam';
    const cam = swap ? chaseCam : fpvCamera;
    const aspect = cam.aspect;
    cam.aspect = r.width / r.height;
    cam.updateProjectionMatrix();
    const droneWasVisible = drone.visible;
    drone.visible = swap;
    const y = innerHeight - r.bottom;
    renderer.setScissorTest(true);
    renderer.setScissor(r.left, y, r.width, r.height);
    renderer.setViewport(r.left, y, r.width, r.height);
    renderer.render(scene, cam);
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, innerWidth, innerHeight);
    drone.visible = droneWasVisible;
    cam.aspect = aspect;
    cam.updateProjectionMatrix();
  }

  function updateFpvHud() {
    if (fpv.hidden) return;
    const swap = viewMode === 'cam';
    setText(el('fpvTag'), swap ? 'CHASE CAM' : 'FPV · CAM 0');
    fpv.classList.toggle('chase', swap);
    // Horizon: rolls against the airframe and moves with pitch.
    const pitchPx = state.pitch * 180 / Math.PI * 2.2;
    el('fpvHorizon').style.transform = `translateY(${pitchPx.toFixed(1)}px) rotate(${(-state.roll * 180 / Math.PI).toFixed(1)}deg)`;
    setText(el('fpvAlt'), 'ALT ' + state.alt.toFixed(1) + ' m');
    setText(el('fpvSpd'), 'SPD ' + Math.hypot(state.vn, state.ve).toFixed(1) + ' m/s');
    setText(el('fpvMode'), el('flyMode').textContent);
    setText(el('fpvHdg'), 'HDG ' + el('flyHdg').textContent.replace('°', ''));
    const t = Math.floor((performance.now() - fpvStartedAt) / 1000);
    setText(el('fpvRec'), 'REC ' + String(Math.floor(t / 60)).padStart(2, '0') + ':' + String(t % 60).padStart(2, '0'));
  }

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

  // ---- worlds and fog of war -------------------------------------------------------
  // Three worlds: the recorded obstacle course, a generated maze and a
  // generated forest (worlds.js). With fog of war on, the map starts dark and
  // the drone uncovers it with its sensor ring (explore.js); obstacles appear
  // only once seen, and the planner routes with what is known so far,
  // replanning when something new blocks the way.
  let worldKind = 'course';
  let world = null;               // the generated maze or forest
  let fogOn = false;
  let exploration = null;
  let lastReveal = 0;
  let mazeStartedAt = 0;
  let mazeSolved = false;
  const envGroup = new THREE.Group();
  scene.add(envGroup);
  let wallMesh = null, trunkMesh = null, canopyMesh = null;
  const exitMarker = new THREE.Group();
  {
    const mat = new THREE.MeshBasicMaterial({ color: 0x69f7cd, transparent: true, opacity: 0.85, side: THREE.DoubleSide, depthWrite: false });
    const ring = new THREE.Mesh(new THREE.RingGeometry(1.3, 1.8, 48), mat);
    ring.rotation.x = -Math.PI / 2;
    ring.position.y = 0.05;
    const beam = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.12, 6, 10), mat);
    beam.position.y = 3;
    exitMarker.add(ring, beam);
    exitMarker.visible = false;
    scene.add(exitMarker);
  }

  // The fog: one texel per exploration cell, laid on the ground over the fence.
  let fogTex = null, fogData = null;
  const fogPlane = new THREE.Mesh(
    new THREE.PlaneGeometry(FENCE.eMax - FENCE.eMin, FENCE.nMax - FENCE.nMin),
    new THREE.MeshBasicMaterial({ color: 0xffffff, transparent: true, depthWrite: false }));
  fogPlane.rotation.x = -Math.PI / 2;
  fogPlane.position.set((FENCE.eMin + FENCE.eMax) / 2, 0.09, -(FENCE.nMin + FENCE.nMax) / 2);
  fogPlane.renderOrder = 5;
  fogPlane.visible = false;
  scene.add(fogPlane);

  const COURSE_EXTRAS = () => [gpsDeniedGroup, typeof nominalRoute !== 'undefined' ? nominalRoute : null,
    gazeboEnvironment.getObjectByName('course_beacons')].filter(Boolean);

  function plannerWorld() {
    const obstacles = fogOn && exploration ? knownObstacles(exploration) : activeObstacles;
    return { obstacles, fence: FENCE };
  }

  const unitBox = new THREE.BoxGeometry(1, 1, 1);
  const hiddenMatrix = new THREE.Matrix4().makeScale(0, 0, 0);
  function buildWorldMeshes() {
    envGroup.clear();
    wallMesh = trunkMesh = canopyMesh = null;
    if (!world) return;
    const obs = world.obstacles;
    if (world.kind === 'maze') {
      wallMesh = new THREE.InstancedMesh(unitBox, new THREE.MeshStandardMaterial({ color: 0x8fa3a8, roughness: 0.8 }), obs.length);
      wallMesh.castShadow = wallMesh.receiveShadow = true;
      envGroup.add(wallMesh);
    } else {
      trunkMesh = new THREE.InstancedMesh(new THREE.CylinderGeometry(1, 1, 1, 8), new THREE.MeshStandardMaterial({ color: 0x6b4a2f, roughness: 0.9 }), obs.length);
      canopyMesh = new THREE.InstancedMesh(new THREE.ConeGeometry(1, 1, 9), new THREE.MeshStandardMaterial({ color: 0x1d5a30, roughness: 0.85 }), obs.length);
      trunkMesh.castShadow = canopyMesh.castShadow = true;
      envGroup.add(trunkMesh, canopyMesh);
    }
    paintWorldMeshes();
  }
  const tmpM = new THREE.Matrix4(), tmpQ = new THREE.Quaternion(), tmpP = new THREE.Vector3(), tmpS = new THREE.Vector3();
  function shown(i) { return !fogOn || !exploration || exploration.found[i] === 1; }
  function paintWorldMeshes() {
    if (world) {
      world.obstacles.forEach((ob, i) => {
        const on = shown(i);
        if (wallMesh) {
          tmpP.set(ob.east, ob.h / 2, -ob.north); tmpS.set(ob.sizeE, ob.h, ob.sizeN);
          wallMesh.setMatrixAt(i, on ? tmpM.compose(tmpP, tmpQ, tmpS) : hiddenMatrix);
        } else {
          const trunkH = ob.h * 0.35;
          tmpP.set(ob.east, trunkH / 2, -ob.north); tmpS.set(ob.trunk, trunkH, ob.trunk);
          trunkMesh.setMatrixAt(i, on ? tmpM.compose(tmpP, tmpQ, tmpS) : hiddenMatrix);
          const ch = ob.h - trunkH * 0.7;
          tmpP.set(ob.east, ob.h - ch / 2, -ob.north); tmpS.set(ob.canopy * 0.8, ch, ob.canopy * 0.8);
          canopyMesh.setMatrixAt(i, on ? tmpM.compose(tmpP, tmpQ, tmpS) : hiddenMatrix);
        }
      });
      for (const m of [wallMesh, trunkMesh, canopyMesh]) if (m) m.instanceMatrix.needsUpdate = true;
    } else {
      obstacleMeshes.forEach(({ mesh, roof }, i) => {
        mesh.visible = shown(i);
        if (roof) roof.visible = shown(i);
      });
    }
    if (world && world.exit) {
      exitMarker.position.copy(toWorld(world.exit.north, world.exit.east, 0));
      exitMarker.visible = !fogOn || !exploration || isSeen(exploration, world.exit.north, world.exit.east);
    } else {
      exitMarker.visible = false;
    }
  }

  function resetFog() {
    exploration = createExploration(FENCE, activeObstacles);
    if (!fogTex || fogTex.image.width !== exploration.cols || fogTex.image.height !== exploration.rows) {
      fogData = new Uint8Array(exploration.cols * exploration.rows * 4);
      fogTex = new THREE.DataTexture(fogData, exploration.cols, exploration.rows, THREE.RGBAFormat);
      fogTex.magFilter = fogTex.minFilter = THREE.LinearFilter;
      fogPlane.material.map = fogTex;
      fogPlane.material.needsUpdate = true;
    }
    for (let i = 0; i < fogData.length; i += 4) { fogData[i] = 4; fogData[i + 1] = 9; fogData[i + 2] = 10; }
    lastReveal = 0;
  }
  function paintFog() {
    if (!fogTex) return;
    const st = exploration.state;
    for (let i = 0; i < st.length; i++) fogData[i * 4 + 3] = st[i] === FOG.VISIBLE ? 0 : st[i] === FOG.SEEN ? 120 : 240;
    fogTex.needsUpdate = true;
  }

  function setFog(on, quiet) {
    fogOn = on;
    el('flyFogBtn').classList.toggle('on', on);
    fogPlane.visible = active && on;
    if (on) { resetFog(); senseNow(); }
    paintWorldMeshes();
    paintExplored();
    if (!quiet) say(on ? '<strong>FOG OF WAR</strong> → the map is unknown; fly to uncover it'
      : '<strong>FOG OF WAR</strong> → off; the whole map is known');
  }

  function paintExplored() {
    const pct = fogOn && exploration ? Math.round(exploredFraction(exploration) * 100) : 100;
    setText(el('flyExplored'), fogOn ? pct + '%' : 'all');
    el('flyExploredBar').style.width = pct + '%';
  }

  // Run the sensor now: uncover cells, show newly found obstacles and
  // replan if one of them is in the way.
  function senseNow() {
    if (!fogOn || !exploration || !state) return;
    const fresh = reveal(exploration, { north: state.north, east: state.east, alt: Math.max(state.alt, 0.5) });
    paintFog();
    paintExplored();
    if (fresh.length) {
      paintWorldMeshes();
      replanIfBlocked(fresh.map(i => exploration.obstacles[i]));
    } else if (world && world.exit && !exitMarker.visible && isSeen(exploration, world.exit.north, world.exit.east)) {
      paintWorldMeshes();
    }
  }

  function replanIfBlocked(fresh) {
    const g = state.goto || pendingGoto;
    if (!g) return;
    const rest = remaining(g);
    const margin = limits().bodyRadius + 0.8;
    let prev = { north: state.north, east: state.east };
    let blocked = null;
    for (const p of rest.path) {
      const len = Math.hypot(p.north - prev.north, p.east - prev.east);
      for (let t = 0; t <= 1 && !blocked; t += 0.25 / Math.max(len, 0.25)) {
        const n = prev.north + (p.north - prev.north) * t, e = prev.east + (p.east - prev.east) * t;
        blocked = fresh.find(ob => obstacleTop(ob) + 1 > g.alt
          && Math.abs(n - ob.north) < ob.sizeN / 2 + margin && Math.abs(e - ob.east) < ob.sizeE / 2 + margin);
      }
      if (blocked) break;
      prev = p;
    }
    if (!blocked) return;
    const plan = planRoute(state, rest.waypoints, plannerWorld(), limits());
    if (pendingGoto) pendingGoto = plan;
    else if (state.goto) { state = requestGoto(state, plan); lastPathDraw = 0; }
    if (performance.now() > messageUntil - MESSAGE_MS + 1200) {
      say(`<strong>FOUND ${blocked.name}</strong> → in the way; replanned around it (${plan.length.toFixed(0)} m to go)`);
    }
  }

  function loadWorld(kind, seed) {
    if (!['course', 'maze', 'forest'].includes(kind)) kind = 'course';
    worldKind = kind;
    const pad = COURSE_PADS.launch;
    seed = seed == null ? Math.floor(Math.random() * 1e6) : seed;
    world = kind === 'maze' ? makeMaze(seed, FENCE, pad) : kind === 'forest' ? makeForest(seed, FENCE, pad) : null;
    setCourseGeometry(OBSTACLES);
    if (world) activeObstacles = world.obstacles;
    FENCE.altMax = world ? world.altMax : 12;
    obstacleMeshes.forEach(({ mesh, roof }) => { mesh.visible = !world; if (roof) roof.visible = !world; });
    COURSE_EXTRAS().forEach(o => { o.visible = !world; });
    panel.querySelectorAll('[data-world]').forEach(b => b.classList.toggle('on', b.dataset.world === kind));
    el('flyNewBtn').disabled = !world;
    buildWorldMeshes();
    pendingGoto = null;
    resetToPad();
    mazeStartedAt = 0;
    mazeSolved = false;
    setFog(world ? true : fogOn, true);
    const names = { course: 'OBSTACLE COURSE', maze: 'MAZE', forest: 'FOREST' };
    const tips = {
      course: 'the recorded Gazebo course',
      maze: `find the exit (the green beacon). Walls are ${MAZE.height} m, ceiling ${world ? world.altMax : ''} m: no flying over`,
      forest: 'trees from 5 to 13 m; climb with W to fly over the short ones',
    };
    say(`<strong>${names[kind]}</strong> → ${tips[kind]}${world ? ` · map ${seed}` : ''}`);
  }

  function unloadWorld() {
    world = null;
    worldKind = 'course';
    envGroup.clear();
    exitMarker.visible = false;
    fogPlane.visible = false;
    fogOn = false;
    exploration = null;
    FENCE.altMax = 12;
    setCourseGeometry(OBSTACLES);
    obstacleMeshes.forEach(({ mesh, roof }) => { mesh.visible = true; if (roof) roof.visible = true; });
    COURSE_EXTRAS().forEach(o => { o.visible = true; });
  }

  function checkMaze(now) {
    if (!world || world.kind !== 'maze' || mazeSolved || !state) return;
    if (!mazeStartedAt && state.mode !== 'DISARMED') mazeStartedAt = now;
    if (Math.hypot(state.north - world.exit.north, state.east - world.exit.east) < 2) {
      mazeSolved = true;
      const secs = Math.round((now - (mazeStartedAt || now)) / 1000);
      say(`<strong>MAZE SOLVED</strong> → in ${Math.floor(secs / 60)}:${String(secs % 60).padStart(2, '0')}, ${exploration ? Math.round(exploredFraction(exploration) * 100) + '% explored' : ''}. N for a new maze`);
    }
  }

  // ---- click-to-go and routes ------------------------------------------------------
  // Click the ground (in any view, without dragging) and the drone plans a
  // path around the obstacles (path-planner.js), flies it and holds on the
  // point: PX4's "go to location" with a planner in front. Shift+click adds
  // waypoints to a route that is flown in order. Any stick, Hold or Land
  // cancels it; clicking while on the ground takes off first.
  let pendingGoto = null;          // a plan made before take-off finished
  const GOTO_COLOR = 0xffb547;
  const markMat = new THREE.MeshBasicMaterial({ color: GOTO_COLOR, transparent: true, opacity: 0.9, side: THREE.DoubleSide, depthWrite: false });
  const ringGeom = new THREE.RingGeometry(0.9, 1.25, 48);
  const dotGeom = new THREE.CircleGeometry(0.22, 20);
  const poleGeom = new THREE.CylinderGeometry(0.03, 0.03, 1, 8);
  const tipGeom = new THREE.SphereGeometry(0.14, 12, 8);
  const labelCache = {};
  function labelMaterial(text) {
    if (labelCache[text]) return labelCache[text];
    const c = document.createElement('canvas');
    c.width = c.height = 64;
    const g = c.getContext('2d');
    g.fillStyle = '#ffb547';
    g.beginPath(); g.arc(32, 32, 28, 0, Math.PI * 2); g.fill();
    g.fillStyle = '#050a0b';
    g.font = 'bold 34px sans-serif';
    g.textAlign = 'center'; g.textBaseline = 'middle';
    g.fillText(text, 32, 34);
    const tex = new THREE.CanvasTexture(c);
    return (labelCache[text] = new THREE.SpriteMaterial({ map: tex, depthTest: false, transparent: true }));
  }
  function makeWaypointMarker() {
    const m = new THREE.Group();
    const ring = new THREE.Mesh(ringGeom, markMat);
    ring.rotation.x = -Math.PI / 2;
    ring.position.y = 0.04;
    const dot = new THREE.Mesh(dotGeom, markMat);
    dot.rotation.x = -Math.PI / 2;
    dot.position.y = 0.05;
    const pole = new THREE.Mesh(poleGeom, markMat);
    pole.name = 'pole';
    const tip = new THREE.Mesh(tipGeom, markMat);
    tip.name = 'tip';
    const label = new THREE.Sprite(labelMaterial('1'));
    label.name = 'label';
    label.scale.set(1.1, 1.1, 1);
    m.add(ring, dot, pole, tip, label);
    scene.add(m);
    return m;
  }
  const wpMarkers = [];
  // The planned path: a thick line (Line2) from the drone through every
  // point still to fly, redrawn about 12 times a second.
  const pathMat = new THREE.LineMaterial({ color: GOTO_COLOR, linewidth: 4, transparent: true, opacity: 0.95, resolution: trailResolution() });
  const pathLine = new THREE.Line2(new THREE.LineGeometry(), pathMat);
  pathLine.frustumCulled = false;
  pathLine.visible = false;
  scene.add(pathLine);
  let lastPathDraw = 0;
  window.addEventListener('resize', () => { pathMat.resolution.copy(trailResolution()); });

  // The part of the plan still to fly: path points from the current leg on,
  // and the waypoints they belong to.
  function remaining(g) {
    if (!g) return { path: [], waypoints: [] };
    const path = (g.path || [{ north: g.north, east: g.east, wp: 0 }]).slice(g.leg || 0);
    const firstWp = path.find(p => p.wp != null);
    const from = firstWp ? firstWp.wp : (g.waypoints || []).length;
    return { path, waypoints: (g.waypoints || []).slice(from), firstIndex: from };
  }

  function showRoute() {
    const g = active && ((state && state.goto) || pendingGoto);
    const rest = remaining(g);
    while (wpMarkers.length < rest.waypoints.length) wpMarkers.push(makeWaypointMarker());
    wpMarkers.forEach((m, i) => {
      const w = rest.waypoints[i];
      m.visible = Boolean(w);
      if (!w) return;
      m.position.copy(toWorld(w.north, w.east, 0));
      const final = i === rest.waypoints.length - 1;
      const h = final ? g.alt : 0;
      const pole = m.getObjectByName('pole');
      pole.visible = m.getObjectByName('tip').visible = final;
      pole.scale.y = Math.max(h, 0.01);
      pole.position.y = h / 2;
      m.getObjectByName('tip').position.y = h;
      const label = m.getObjectByName('label');
      label.visible = rest.waypoints.length > 1;
      label.material = labelMaterial(String(rest.firstIndex + i + 1));
      label.position.y = (final ? h : 0) + 1.2;
    });
    pathLine.visible = rest.path.length > 0;
    const now = performance.now();
    if (!pathLine.visible || now - lastPathDraw < 80) return;
    lastPathDraw = now;
    const pts = [drone.position.x, drone.position.y, drone.position.z];
    for (const q of rest.path) {
      const v = toWorld(q.north, q.east, -g.alt);
      pts.push(v.x, v.y, v.z);
    }
    const geom = new THREE.LineGeometry();
    geom.setPositions(pts);
    pathLine.geometry.dispose();
    pathLine.geometry = geom;
    pathLine.computeLineDistances();
  }
  function hideRoute() {
    wpMarkers.forEach(m => { m.visible = false; });
    pathLine.visible = false;
  }

  function compass(dn, de) {
    const names = ['north', 'north-east', 'east', 'south-east', 'south', 'south-west', 'west', 'north-west'];
    return names[Math.round(((Math.atan2(de, dn) * 180 / Math.PI + 360) % 360) / 45) % 8];
  }

  // Plan to a clicked point. With `append`, add it to the current route.
  function goTo(north, east, append) {
    const known = plannerWorld();
    const current = (state && state.goto) || pendingGoto;
    const waypoints = append && current ? [...remaining(current).waypoints, { north, east }] : [{ north, east }];
    const plan = planRoute(state, waypoints, known, limits());
    const last = plan.waypoints[plan.waypoints.length - 1];
    const how = plan.over ? `, climbing to ${plan.alt.toFixed(1)} m to clear ${plan.over}`
      : plan.detour ? ', planned around the obstacles' : '';
    const what = waypoints.length > 1
      ? `route of ${waypoints.length} waypoints, ${plan.length.toFixed(0)} m${how}`
      : `${Math.hypot(last.north - state.north, last.east - state.east).toFixed(0)} m ${compass(last.north - state.north, last.east - state.east)}${how}`;
    if (state.mode === 'DISARMED' || state.mode === 'TAKEOFF') {
      pendingGoto = plan;
      if (state.mode === 'DISARMED') takeOff();
      say(`<strong>GO TO</strong> → taking off first, then ${what}`);
      return;
    }
    if (state.mode === 'LAND') {
      say('<strong>LANDING</strong> → take off again to fly somewhere new');
      return;
    }
    pendingGoto = null;
    lastPathDraw = 0;
    state = requestGoto(state, plan);
    say(`<strong>GO TO</strong> → ${what}. Shift+click adds a waypoint; any stick takes over`);
  }

  const raycaster = new THREE.Raycaster();
  const groundPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  const hit = new THREE.Vector3();
  let down = null;
  renderer.domElement.addEventListener('pointerdown', e => {
    down = active && e.button === 0 ? { x: e.clientX, y: e.clientY, t: performance.now() } : null;
  });
  renderer.domElement.addEventListener('pointerup', e => {
    if (!active || !down || e.button !== 0 || !state) return;
    const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
    const quick = performance.now() - down.t < 600;
    down = null;
    if (moved > 6 || !quick || !guide.hidden || !missionPicker.hidden) return;   // a drag turns the view
    const r = renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    raycaster.setFromCamera(ndc, activeCamera());
    if (!raycaster.ray.intersectPlane(groundPlane, hit)) return;
    if (raycaster.ray.origin.distanceTo(hit) > 400) return;   // the horizon
    goTo(-hit.z, hit.x, e.shiftKey);   // world (x, y, z) = (east, up, -north)
  });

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
    if (action === 'hold' || action === 'land' || action === 'reset') pendingGoto = null;
    if (action === 'camera') { cycleView(); return; }
    if (action === 'fog') { setFog(!fogOn); return; }
    if (action === 'newworld') { loadWorld(worldKind === 'course' ? 'maze' : worldKind, Math.floor(Math.random() * 1e6)); return; }
    if (action === 'tabletop') { setView(viewMode === 'table' ? 'chase' : 'table'); return; }
    if (action === 'fpv') { showFpv(!fpvOn); return; }
    if (action === 'guide') { if (guide.hidden) openGuide(); else closeGuide(); return; }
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
    const modeNames = { DISARMED: 'DISARMED', TAKEOFF: 'TAKEOFF', POSCTL: 'POSITION', HOLD: 'HOLD', LAND: 'LAND', GOTO: 'GO TO' };
    const m = el('flyMode');
    setText(m, modeNames[state.mode]);
    m.dataset.mode = state.mode;
    setText(el('flyPreset'), SPEED_PRESETS[presetIndex].name);
    setText(el('flyAlt'), state.alt.toFixed(1) + ' m');
    setText(el('flySpd'), Math.hypot(state.vn, state.ve).toFixed(1) + ' m/s');
    setText(el('flyVs'), state.vu.toFixed(1) + ' m/s');
    const hdg = ((state.yaw * 180 / Math.PI) % 360 + 360) % 360;
    setText(el('flyHdg'), String(Math.round(hdg) % 360).padStart(3, '0') + '°');
    // Left stick: yaw across, throttle up. Right stick: roll across, pitch up.
    const dot = (id, x, y) => { el(id).style.transform = `translate(${(x * 11).toFixed(1)}px, ${(-y * 11).toFixed(1)}px)`; };
    dot('flyStickL', sticks.yaw, sticks.throttle);
    dot('flyStickR', sticks.right, sticks.forward);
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
    if (!active || typingTarget(e)) return;
    if (!guide.hidden) {
      if (e.code === 'Escape' || e.code === 'Enter' || e.code === 'Slash' || e.code === 'F1') { e.preventDefault(); closeGuide(); return; }
      // Practice: light the key up, fly nothing.
      if (isFlightKey(e.code)) { e.preventDefault(); litKey(e.code, true); }
      return;
    }
    if (!isFlightKey(e.code)) return;
    e.preventDefault();
    if (e.repeat) return;
    held.add(e.code);
    const action = actionForKey(e.code);
    if (action && action !== 'arm') act(action);
  });
  window.addEventListener('keyup', e => {
    if (!active || !isFlightKey(e.code)) return;
    litKey(e.code, false);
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
    setView(VIEWS[(i + 1) % VIEWS.length]);
  }

  // Tabletop: the whole course from high up at an angle, like a model on a
  // table. Drag to turn it, scroll to zoom, click to send the drone.
  function setView(v) {
    viewMode = v;
    if (v === 'chase') updateChaseCamera(true);
    if (v === 'table') {
      const cn = (FENCE.nMin + FENCE.nMax) / 2, ce = (FENCE.eMin + FENCE.eMax) / 2;
      controls.target.copy(toWorld(cn, ce, 0));
      camera.position.copy(toWorld(cn - 42, ce + 30, -48));
      camera.lookAt(controls.target);
      controls.update();
      say('<strong>TABLETOP</strong> → click to send the drone, Shift+click to build a route, drag to turn');
    }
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
    const navFly = document.querySelector('.site-nav .nav-fly');
    const navDemo = document.querySelector('.site-nav a[href="/demo/"]');
    if (navFly) { if (fly) navFly.setAttribute('aria-current', 'page'); else navFly.removeAttribute('aria-current'); }
    if (navDemo) { if (fly) navDemo.removeAttribute('aria-current'); else navDemo.setAttribute('aria-current', 'page'); }
  }

  function start() {
    playing = false;
    setCourseGeometry(OBSTACLES);
    if (trailLine) trailLine.visible = false;
    if (fusionLine) fusionLine.visible = false;
    lidarGroup.visible = false;
    fenceBox.visible = true;
    waypointObjects.forEach(o => { o.visible = false; });
    fpvCamera.rotation.order = 'YXZ';
    fpvCamera.rotation.x = FPV_UPTILT;
    showFpv(fpvOn);
    fpvStartedAt = performance.now();
    const q = new URLSearchParams(location.search);
    const seedParam = q.get('seed');
    loadWorld(q.get('world') || worldKind, seedParam != null ? Number(seedParam) : null);
    viewMode = 'chase';
    updateChaseCamera(true);
    controls.target.copy(drone.position);
    applyViewMode();
    if (!world) say('Manual flight <strong>— hold Space to take off</strong>');
    if (!guideSeen() && !IS_MOBILE) openGuide();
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
    pendingGoto = null;
    unloadWorld();
    hideRoute();
    setSourceLabel(false);
    panel.hidden = true;
    hud.decision.classList.remove('active');
    if (trailLine) trailLine.visible = true;
    if (fusionLine) fusionLine.visible = true;
    lidarGroup.visible = hud.toggleLidar.checked;
    fenceBox.visible = el('toggleFence').checked;
    waypointObjects.forEach(o => { o.visible = true; });
    fpvCamera.rotation.x = 0;
    fpv.hidden = true;
    guide.hidden = true;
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
    // The mission menu or the guide is open over the flight: hover and ignore the keys.
    if (!missionPicker.hidden || !guide.hidden) {
      held.clear();
      sticks = { throttle: 0, yaw: 0, forward: 0, right: 0 };
      if (state.mode === 'POSCTL' || state.mode === 'GOTO') state = requestMode(state, 'HOLD');
      pendingGoto = null;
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
    const before = state.mode;
    state = applyStickOverride(state, sticks);
    if (before === 'GOTO' && state.mode === 'POSCTL') say('<strong>POSITION</strong> → you took over from the go-to');
    if (pendingGoto && state.mode === 'POSCTL' && before === 'TAKEOFF') pendingGoto = null;
    const physWorld = { obstacles: activeObstacles, fence: FENCE };
    const opts = { scale: SPEED_PRESETS[presetIndex].scale, limits: limits() };
    acc += dt;
    while (acc >= SUBSTEP) {
      acc -= SUBSTEP;
      const r = stepFlight(state, sticks, SUBSTEP, physWorld, opts);
      state = r.state;
      for (const ev of r.events) {
        if (ev.type === 'contact' && ev.name !== lastContact) {
          lastContact = ev.name;
          say(`<strong>CONTACT ${ev.name}</strong> → the airframe touched the obstacle`);
        } else if (ev.type === 'fence' && now > messageUntil) {
          say('<strong>GEOFENCE</strong> → stopped at the boundary');
        } else if (ev.type === 'takeoff-complete' && pendingGoto) {
          state = requestGoto(state, pendingGoto);
          pendingGoto = null;
        } else if (ev.type === 'waypoint') {
          say(`<strong>WAYPOINT ${ev.index + 1}</strong> → passed; on to the next`);
        } else if (ev.type === 'arrived') {
          say('<strong>ARRIVED</strong> → holding here; click again to go somewhere else');
        } else if (ev.type === 'landed') {
          say('<strong>LANDED</strong> → disarmed; hold Space to fly again');
        }
      }
    }
    if (!message) lastContact = '';
    placeDrone();
    if (fogOn && now - lastReveal > 100) { lastReveal = now; senseNow(); }
    checkMaze(now);
    showRoute();
    if (viewMode === 'chase') updateChaseCamera(false);
    if (viewMode === 'orbit') controls.target.lerp(drone.position, 0.1);
    updatePanel(now);
    updateFpvHud();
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
    enter, exit, leave, tick, cycleView, renderPip, openGuide,
  };
})();

// Deep link: /demo/?fly=1 opens straight into manual flight.
if (/[?&]fly=1\b/.test(location.search)) FlyMode.enter();
