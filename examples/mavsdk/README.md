# MAVSDK baseline scripts

Earlier standalone MAVSDK examples, kept as baselines. The current mission stack is the ROS 2 package in `src/px4_offboard` (see the main README).

| Script | What it does |
| --- | --- |
| `fly.py` | Minimal takeoff, 10 s hover, land |
| `mission.py` | Lawnmower grid scan, 3×3 GPS waypoint mission, CSV telemetry |
| `obstacle_avoidance.py` | Pre-planned 8-waypoint path around all 5 obstacles |
| `offboard_avoidance.py` | Reactive OFFBOARD loop with geometry detection and NED control |
| `plot_flight.py` | Post-flight plot of the newest `flight_log_*.csv` in the repository root |

Run them from the repository root with PX4 SITL up, for example `python3 examples/mavsdk/fly.py`. Logs are written to the current directory.
