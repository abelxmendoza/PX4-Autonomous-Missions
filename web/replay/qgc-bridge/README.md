# QGroundControl bridge

Connects the Flight Deck's browser drone to [QGroundControl](https://qgroundcontrol.com).
QGC sees a PX4 quadcopter: its position on the map, attitude, speed, PX4 flight
mode, GPS, battery and landed state. From QGC you can take off, land, switch to
Hold or Position mode, change a few PX4 parameters, and fly it with QGC's virtual
joystick or a gamepad.

The drone is the browser SIM (jMAVSim physics with a PX4-style controller), not
PX4. Nothing it reports is flight evidence.

```
browser page  <-- WebSocket ws://127.0.0.1:5761 -->  bridge  <-- MAVLink 2 over UDP -->  QGroundControl (UDP 14550)
```

A web page cannot send UDP, so this small Node process sits in between.

## Run it

1. Start the bridge (Node 18 or later):

   ```sh
   cd web/replay
   npm install
   npm run qgc-bridge
   ```

2. Open the Flight Deck (the live demo or a local copy), click **Missions**, then
   **Fly it yourself**, then **Connect QGC** in the flight panel. To connect on
   load, add `?qgc=1` to the URL.
3. Start QGroundControl. It listens on UDP 14550 by default and connects on its
   own; the panel then says "QGroundControl connected".

Chrome and Firefox let an https page connect to `ws://127.0.0.1`. Safari blocks
it, so use one of those, or serve the page locally (`python3 -m http.server` in
`web/replay`, then open `http://localhost:8000/demo/`).

## What QGC can do

| In QGroundControl | Sim does |
| --- | --- |
| Takeoff slider (arm + take off) | arms and climbs to `MIS_TAKEOFF_ALT` |
| Land | descends at `MPC_LAND_SPEED`, disarms on touchdown |
| Flight mode: Hold | brakes and holds position |
| Flight mode: Position (or Altitude, Manual) | Position mode, sticks command velocity |
| Virtual joystick or gamepad (`MANUAL_CONTROL`) | flies the drone when no keyboard flight key is held |
| Parameters `MIS_TAKEOFF_ALT`, `MPC_XY_VEL_MAX`, `MPC_Z_VEL_MAX_UP`, `MPC_Z_VEL_MAX_DN`, `MPC_TILTMAX_AIR`, `MPC_LAND_SPEED` | change the sim's limits live |

Not supported yet: missions and Return. QGC sees an empty mission and those
commands are answered as unsupported. Moving a stick while in Hold switches back
to Position mode, as PX4 does.

## Options

```sh
node qgc-bridge/bridge.js --qgc 192.168.1.20:14550   # QGC on another machine
node qgc-bridge/bridge.js --ws-port 5761             # page connection port
node qgc-bridge/bridge.js --home 47.397742,8.545594,488   # map position of the launch pad (lat,lon,alt m)
```

The home defaults to PX4 SITL's default location.
