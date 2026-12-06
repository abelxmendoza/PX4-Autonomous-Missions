// Page side of the QGroundControl bridge (qgc-bridge/bridge.js).
//
// Opens a WebSocket to the bridge on this computer, streams the browser
// sim's state to it about 20 times a second, and hands back what QGC sends:
// mode commands, joystick sticks and parameter changes. Plain script, no
// DOM: fly-mode.js owns the panel and decides what to do with each message.

const QgcLink = (() => {
  const URL = 'ws://127.0.0.1:5761';
  const SEND_MS = 50;
  const STICK_FRESH_MS = 500;

  let ws = null;
  let status = 'off';           // off | connecting | bridge | gcs | failed
  let lastSend = 0;
  let sticks = null;
  let sticksAt = 0;
  let limits = {};
  const listeners = { status: [], command: [] };

  function emit(kind, value) {
    for (const fn of listeners[kind]) fn(value);
  }

  function setStatus(s) {
    if (s === status) return;
    status = s;
    emit('status', s);
  }

  function connect() {
    if (ws && (ws.readyState === 0 || ws.readyState === 1)) return;
    setStatus('connecting');
    try {
      ws = new WebSocket(URL);
    } catch (e) {
      setStatus('failed');
      return;
    }
    ws.onopen = () => setStatus('bridge');
    ws.onclose = () => { ws = null; sticks = null; setStatus(status === 'connecting' ? 'failed' : 'off'); };
    ws.onerror = () => {};
    ws.onmessage = ev => {
      let msg;
      try { msg = JSON.parse(ev.data); } catch (e) { return; }
      if (msg.type === 'hello') setStatus(msg.gcs ? 'gcs' : 'bridge');
      else if (msg.type === 'gcs') setStatus(msg.connected ? 'gcs' : 'bridge');
      else if (msg.type === 'sticks') { sticks = msg; sticksAt = performance.now(); }
      else if (msg.type === 'limits') limits = msg.limits || {};
      else if (msg.type === 'command') emit('command', msg.action);
    };
  }

  function disconnect() {
    if (ws) ws.close();
    ws = null;
    sticks = null;
    setStatus('off');
  }

  function publish(state, now) {
    if (!ws || ws.readyState !== 1 || now - lastSend < SEND_MS) return;
    lastSend = now;
    ws.send(JSON.stringify({
      type: 'state', mode: state.mode, landed: state.landed,
      north: state.north, east: state.east, alt: state.alt,
      vn: state.vn, ve: state.ve, vu: state.vu,
      roll: state.roll, pitch: state.pitch, yaw: state.yaw,
      rates: state.rates, thrust: state.ctl ? state.ctl.thrust : 0,
    }));
  }

  // QGC's virtual joystick or gamepad, if it sent a frame recently.
  function currentSticks(now) {
    if (!sticks || now - sticksAt > STICK_FRESH_MS) return null;
    return { throttle: sticks.throttle, yaw: sticks.yaw, forward: sticks.forward, right: sticks.right };
  }

  return {
    connect, disconnect, publish, currentSticks,
    get status() { return status; },
    get limits() { return limits; },
    on(kind, fn) { listeners[kind].push(fn); },
  };
})();
