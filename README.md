# PX4 / ROS 2 Autonomy & Verification Platform

A software-in-the-loop autonomous UAV platform built with ROS 2, PX4, Gazebo, MAVSDK, and MAVLink for developing, fault-testing, replaying, and verifying autonomous flight behavior.

**Project direction:** Autonomous Fleet Lab — reproducible mission experiments with requirement-linked evidence. [Current capabilities and next acceptance gate](docs/PRODUCT_DIRECTION.md) · [October 20 consolidation](docs/consolidation_20261020.md).

**Built by Abel Mendoza.** PX4 stabilizes and controls the simulated aircraft. Abel implemented the ROS 2 mission logic, navigation and safety integration, sensor bridges, cooperative coordinator, telemetry pipeline, replay, and requirement-based verification around it. The purpose is to make autonomous behavior observable and testable when something fails.

```mermaid
flowchart LR
    G[Gazebo: physics and sensors] <--> P[PX4: estimator and flight control]
    P <-->|Micro XRCE-DDS| R[ROS 2 autonomy]
    M[MAVSDK baseline scripts] <-->|MAVLink| P
    R --> E[Mission executive / coordinator]
    E --> N[Navigation and safety]
    N -->|Targets| P
    R --> T[Recorded telemetry]
    T --> V[Requirement verification]
    V --> F[PASS / FAIL / SKIP evidence]
    T --> B[Browser replay]
```

**See it in 32–64 seconds:** [browser replay](https://replay-sepia-tau.vercel.app/demo/) · [local replay source](web/replay/demo/index.html) · [golden demo and reproduction](docs/golden_demo.md). The hosted URL is an existing deployment; changes in this checkout require publishing before they appear there. The new flagship is the 64-second **Fault, Recovery, Verification** recording; choose 2× playback for a 32-second overview. No PX4/Gazebo installation is needed to inspect the checked-in reports or serve the replay.

**The engineering story:** a commanded fault lands one vehicle → fresh landing/disarm evidence gates reassignment → the surviving vehicle completes four point visits → both land → an independent verifier checks the recorded evidence. This focused scenario uses known-map routing, not LiDAR or camera navigation.

| Measured engineering result | Evidence |
| --- | --- |
| Fresh recovery flight: **641 samples**, **2 reassignments**, **8.095491 m** minimum horizontal separation against a **2.5 m** requirement | [Report](evidence/swarm/golden_report.json) · [raw log](evidence/swarm/golden_recovery.jsonl.gz) |
| **26 catalog requirements**, mapped to 19 single-vehicle verifier checks (incl. stereo/IMU fusion, velocity PID, loss-of-control) and cooperative acceptance behavior | [Requirements](docs/REQUIREMENTS.md) · [verification matrix](docs/verification_matrix.md) |
| **9 curated cases**: 7 SITL recordings (two are live stereo flights pinned as expected failures) and 2 kinematic before/after traces; all expected outcomes reproduced | [Evidence manifest](evidence/manifest.json) |
| **937 Python tests passed with ROS in the October 16 run**; newer consolidation results are recorded separately; C++ CTest checks shared golden vectors | [Dated results and scope](docs/consolidation_20261020.md) |
| **2 documented defects**: premature task completion and dropped terminal replay evidence | [Coordinator case study](docs/case_studies/swarm-endpoint-acceptance.md) · [replay boundary case](docs/case_studies/replay-terminal-sample.md) |

**Why verification matters:** two recovery tests reported COMPLETE while the drone had only passed within about 0.8–0.9 m of task points. Position-based verification rejected them. The coordinator now requires a closer endpoint visit; the original tests pass unchanged, and the preserved faulty recording must still fail.

**Scope and limits:** the established cooperative PX4 demonstration uses two vehicles on one host; the N-vehicle coordinator has separate kinematic coverage at 1/2/3/5/10 vehicles; no hardware or HIL validation (a hardware-vehicle class and test architecture exist, but no physical flight controller has been connected). GPS-loss work is **PX4 estimator integration using simulated external odometry under GPS-aiding loss**: Gazebo pose plus modeled noise/drift, not visual SLAM or camera localization. ArUco detection does not steer the two-vehicle mission. A separate precision-land mode can take over once the vehicle is airborne, and an integrated seeding sortie hands that same controller the only trajectory stream after a staged return. One headless precision-land flight landed 0.098 m horizontally from search-field marker 4. One headless integrated sortie then released, returned, and landed 0.098 m from the same marker. Both reports are single runs, not part of the pinned evidence manifest, and no physical aircraft has been flown. A PASS applies only to documented checks; skipped checks, incomplete single-vehicle logs and unexercised faults are not proof of full mission success. Sampled separation does not prove continuous collision freedom or landing-pad accuracy.

## Validation platform

Beyond the autonomy stack, the repository is a firmware-validation harness. Each piece says what has and has not been executed:

| Piece | What it is | Docs |
| --- | --- | --- |
| **CI** | GitHub Actions: ROS-free unit tests, replay/fault/requirement validation with JUnit and report artifacts, C++ CMake/CTest, blocking ROS 2 job. `make ci` reproduces it locally | [CI.md](docs/CI.md) |
| **Requirement registry** | 35 requirements (EST/CTRL/SAFE/COMMS/RECOVERY/HIL) evaluated into JSON + Markdown with Requirement -> Test -> Evidence -> Result. No evidence, no PASS; 3 are declared known-open and fail | [REQUIREMENTS.md](docs/REQUIREMENTS.md) |
| **Fault injection** | YAML scenarios (VO dropout, delay, jitter, corruption, frozen sensors, estimator reset, MAVLink loss, disconnect) with per-fault expected/observed/recovery evidence. Found and fixed a frozen-VO acceptance bug | [FAULT_INJECTION.md](docs/FAULT_INJECTION.md) |
| **Vehicle abstraction** | `VehicleInterface` over simulation, PX4 SITL (verified live) and PX4 hardware (mock only, telemetry-only by default) | [HIL_ARCHITECTURE.md](docs/HIL_ARCHITECTURE.md) |
| **Comms** | MAVLink v2 codec byte-checked against pymavlink and a C++ port, serial/UDP transports, link supervision, I2C/SPI mocks | [HIL_ARCHITECTURE.md](docs/HIL_ARCHITECTURE.md) |
| **Bench rig** | Virtual motor/thrust test stand served over real Modbus TCP; scripted fault-injection campaign scored against 4 requirements | [bench_rig.md](docs/bench_rig.md) |
| **Regression comparison** | `python tools/compare_runs.py baseline.csv candidate.csv` with explicit run-to-run variance handling | [TEST_PLAN.md](docs/TEST_PLAN.md) |
| **Declarative test specs** | Strict YAML mission specs, mock execution, telemetry and requirement-linked reports; no live adapter yet | [test_specs.md](docs/test_specs.md) |
| **Offline evidence tools** | ULog validity/timing checks and recorded depth-policy report verification; synthetic depth is a standalone prototype | [ULog](docs/FLIGHT_LOG_MVP.md) · [Perception](docs/perception_replay.md) |
| **World import** | Experimental RealmForge JSON → static Gazebo obstacles; mission geometry still needs acceptance testing | [World adapter](docs/realmforge_integration.md) |
| **Scanned environments** | Metric phone scans (SpAItial Echo-3 Mesh GLB) → static Gazebo model with budgeted collision, spawn headroom check and PX4 world; API client behind a spend guard. Unit-tested offline; no real scan flown yet | [Scanned environments](docs/scanned_environments.md) |
| **Test plan** | Levels, pass/fail criteria, what was executed and what needs hardware | [TEST_PLAN.md](docs/TEST_PLAN.md) |

```bash
pip install -r requirements-ci.txt && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 make ci     # everything the blocking CI jobs run
python tools/validation_report.py                  # requirement report -> artifacts/validation/
```

## Inspect or reproduce

Offline evidence verification uses Python's standard library:

```bash
python3 scripts/verify_evidence.py
```

Run logic and verification tests (ROS-dependent modules explicitly skip without ROS):

```bash
PYTHONPATH=src/px4_offboard python3 -m pytest src/px4_offboard/test -q
```

Serve the browser replay locally, then open `http://localhost:8000/demo/`:

```bash
python3 -m http.server 8000 --directory web/replay
```

Re-run the flagship on the configured Linux simulation workstation:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/run_swarm_demo.py --dropout
```

## Existing capabilities and ownership

The single-vehicle stack includes a mission state machine, LiDAR reactive avoidance, A* known-map planning, geofence response, resource-aware mission degradation, telemetry, and GPS-aiding-loss estimator integration. The separate cooperative stack coordinates gate/landing-point visits with route reservations, local watchdogs and landing-confirmed reassignment. MAVSDK scripts provide simpler takeoff, grid-scan and avoidance baselines.

PX4, ROS 2, Gazebo, Micro XRCE-DDS, MAVSDK, MAVLink, OpenCV and Three.js are upstream components. This repository's contribution is their autonomy, fault-handling, observation and verification integration. It demonstrates robotics/flight software, systems integration, simulation, and test & validation work; it does not claim to implement PX4's flight-control algorithms.

- [System setup, commands and single-vehicle reference](docs/operations.md)
- [Current cooperative scenario and limits](docs/multi_vehicle.md)
- [Engineering results](docs/engineering_results.md)
- [Curated evidence and provenance](evidence/README.md)
- [Virtual bench rig (Modbus TCP test stand)](docs/bench_rig.md)
- [Repository hygiene audit](docs/repository_hygiene.md)
- [macOS development without the simulator](DEV_MACOS.md)
