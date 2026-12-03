# Autonomous CNC Demo

An autonomous CNC manufacturing cell in simulation, integrating **LinuxCNC**, **ROS 2 Jazzy**, **Nav2** and **Gazebo Harmonic**. A mobile robot fetches stock, loads a CNC mill, the part is localized and probed, machined, inspected, and the cutter-radius compensation is corrected from the measurement. Faults (door jams, blocked routes, e-stop, probe misses, tool wear, bad measurements) can be injected and are detected, recovered or escalated to a human.

> **What is real and what is simulated.** LinuxCNC 2.9.4 performs the actual G-code interpretation and CNC controller execution: validation, motion planning, offsets, cutter compensation, G38.2 probing and the digital I/O handshakes. The machine it drives, the robot, the factory floor, the camera, the probe surface, material removal and the inspection gauge are **simulated or modelled**. Nothing here is connected to physical hardware, and the software e-stop chain is not a safety function. See [docs/LIMITATIONS.md](docs/LIMITATIONS.md).

## Contents
[Why](#why) · [Features](#features) · [Architecture](#architecture) · [Stack](#technology-stack) · [Repository](#repository-structure) · [Prerequisites](#prerequisites) · [Installation](#installation) · [Quick start](#quick-start) · [Running a job](#running-a-job) · [Fault injection](#fault-injection) · [Testing](#testing) · [Reports](#reports-and-metrics) · [Limitations](#known-limitations) · [Roadmap](#roadmap) · [License](#license)

## Why
A CNC machine, a mobile robot and a quality check live in different worlds: G-code and a real-time controller on one side, ROS 2 and robot navigation on the other. This project shows how they can be integrated **without faking the CNC**:

- **LinuxCNC** is a mature open-source CNC controller. Using it means the programs, offsets, probing and handshakes behave as they would on a real machine; there is no Python G-code parser and no ROS-side axis trajectory.
- **ROS 2** coordinates the cell: actions for long-running work (run program, navigate, dock, transfer, inspect), services for short requests, latched topics for state, TF for frames, diagnostics for health.
- **Gazebo Harmonic** simulates the world: the differential-drive AMR with physics, the machine door, chuck jaw and loader joints, and a kinematic view of the CNC axes driven by LinuxCNC's joint feedback.
- The **AMR** (Nav2) moves stock between a rack, the CNC, an inspection station and an output bay, docks precisely and transfers parts with a loader.

What makes it interesting is the integration boundary: one HTTP gateway is the only code that touches LinuxCNC, and it reports success only after reading the controller's state back.

## Features
All of the following are implemented and exercised by the test suites listed under [Testing](#testing).

- **CNC controller integration:** stdlib HTTP gateway around LinuxCNC's Python API. Confirmed commands (offsets, tool table, outputs, e-stop read back), run outcomes `COMPLETED / FAILED(+fault code) / ABORTED / TIMEOUT / ESTOPPED / DISCONNECTED`, controller liveness checks, automatic recovery after a LinuxCNC restart.
- **G-code validation and execution:** programs are validated by LinuxCNC's own interpreter (`rs274`) against soft limits and the tool table before a human may approve them; then executed by LinuxCNC.
- **ROS 2 bridge:** `RunProgram` action and services for outputs, offsets, tool offsets, enable/e-stop/abort, validation; status, joint states (mm → m in one place) and diagnostics.
- **Digital I/O handshakes in G-code:** door and chuck via `M64/M65` outputs and `M66` waits with timeouts; a timeout aborts the program with a named fault code. Pin numbers live in a single file.
- **AMR navigation and docking:** Nav2 (NavFn + Regulated Pure Pursuit, bounded behaviour tree) to staging poses, then a docking controller to 30 mm / 0.05 rad; interlocked part transfers with a loader.
- **Workpiece localization:** a simulated camera estimates the part placement; a validated offset node writes G54 X/Y (bounds, freshness, confidence).
- **Touch probing:** `G38.2` executed by LinuxCNC against a HAL probe input; probed Z sets G54 Z. Probe misses stop the job without changing offsets.
- **Inspection:** simulated gauge measuring the machined boss (size, depth, centre) against tolerances; JSON reports.
- **Feedback correction:** bounded cutter-radius correction (deadband, per-part step limit, cumulative limit, consistency check, large-deviation stop).
- **Orchestration:** one state machine (`IDLE → … → COMPLETED`, `FAULT`, `SAFE_STOP`) with human approval, bounded retries, escalation, operator commands and structured per-job event logs.
- **Fault injection:** 11 simulation-only scenarios (below).
- **Monitoring and reporting:** RViz2 cell view with an operator menu, `cellctl` CLI, diagnostics, per-job JSON event logs, inspection reports, a batch evaluation tool, rosbag2 recording.

## Architecture
```mermaid
flowchart TB
    subgraph ROS["ROS 2 container (Ubuntu 24.04, ROS 2 Jazzy)"]
        CLI["cellctl CLI / RViz2 menu"] -- HTTP --> JM["job_manager<br/>(FastAPI, no ROS)"]
        ORCH["factory_orchestrator<br/>(state machine)"] -- HTTP --> JM
        ORCH -- actions/services --> BR["cnc_bridge"]
        ORCH -- actions --> AMR["amr_server + Nav2"]
        ORCH -- services --> PER["workpiece_perception<br/>(camera model, offset node)"]
        ORCH -- action/services --> INS["inspection_system<br/>(gauge, feedback)"]
        PER -- SetWorkOffset --> BR
        INS -- SetToolOffset --> BR
        SIM["cell_sim world nodes<br/>(I/O, parts, faults)"] <-- ros_gz_bridge --> GZ["Gazebo Harmonic<br/>(world, AMR, CNC model)"]
        AMR <-- ros_gz_bridge --> GZ
        BR -- "/cnc/joint_states" --> SIM
        SIM -- "sensors (/cnc/sim/set_inputs)" --> BR
    end
    subgraph CNC["LinuxCNC container (Debian 13)"]
        GW["gateway (stdlib HTTP :5200)<br/>only linuxcnc/hal importer"] --> LC["LinuxCNC 2.9.4<br/>milltask · motion · HAL"]
    end
    BR -- "HTTP 127.0.0.1:5200" --> GW
```

A typical job:
```mermaid
sequenceDiagram
    actor H as Operator
    participant JM as job_manager
    participant O as orchestrator
    participant A as AMR (Nav2)
    participant P as perception/inspection
    participant B as cnc_bridge
    participant G as gateway
    participant L as LinuxCNC
    H->>JM: submit job
    O->>JM: next job
    O->>B: ValidateProgram
    B->>G: POST /program/validate
    G->>L: rs274 dry run (limits, tools)
    B-->>O: valid
    H->>JM: approve
    O->>A: fetch stock, navigate, dock at CNC
    O->>B: RunProgram cell/load_prep.ngc
    B->>G: POST /program/run
    G->>L: AUTO run (M64 door open, M66 wait for sensor)
    O->>A: transfer part to fixture
    O->>P: ApplyWorkOffset(camera)
    P->>B: SetWorkOffset (G10 L2, read back)
    O->>B: RunProgram cell/probe_part.ngc (G38.2)
    O->>P: ApplyWorkOffset(probe Z)
    O->>B: RunProgram job program
    L-->>B: joint feedback → Gazebo axes, material model
    O->>A: collect, navigate to inspection
    O->>P: Inspect → report
    O->>P: EvaluateFeedback
    P->>B: SetToolOffset (bounded radius correction)
    O->>A: deliver to accept/reject bay, return home
    O->>JM: COMPLETED + metrics
```

Details: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), [docs/GATEWAY_API.md](docs/GATEWAY_API.md), [docs/ROS_INTERFACES.md](docs/ROS_INTERFACES.md).

## Technology stack
Versions tested. The development environment is listed first; a fresh `docker compose build` on 2026-12-03 installed newer upstream patch releases (in brackets), and all tests below passed on both.

| Component | Version |
|---|---|
| LinuxCNC | 2.9.4 (uspace, Debian package `1:2.9.4-2+deb13u1`) |
| Controller OS / Python | Debian 13 "trixie" / Python 3.13.5 (gateway: stdlib + PyYAML) |
| ROS 2 | Jazzy, rclpy 7.1.11 |
| ROS OS / Python | Ubuntu 24.04 / Python 3.12.3 |
| Gazebo | Harmonic 8.11 [8.15] (via `ros-jazzy-ros-gz`, ros_gz_bridge 1.0.22 [1.0.25]) |
| Nav2 | 1.3.x (navigation2 1.3.13 [1.3.14]) |
| RViz2 | 14.1.22 [14.1.24] |
| Job manager | FastAPI 0.165.0, uvicorn 0.55.0, pydantic 2.14.4 |
| Docker | tested with Docker Engine 29.10 |

## Repository structure
```
docker-compose.yml        two containers, host network
docker/linuxcnc/          Dockerfile: Debian 13 + LinuxCNC 2.9.4 (uspace)
docker/ros2/              Dockerfile: ROS 2 Jazzy + Nav2 + Gazebo Harmonic + RViz2
linuxcnc/                 controller side; mounted at /home/cnc/cnc_demo in its container
  config/                 cnc_demo.ini, base.hal, io_map.yaml (all I/O pins), gateway.yaml
  gateway/                server.py (HTTP), controller.py (only LinuxCNC importer), validate.py (rs274)
  programs/               demo program, subs/ (door, chuck, probe, end marker), cell/ (cell steps), test/
  scripts/                start|stop_controller.sh, LinuxCNC/gateway start/stop, run_tests.sh
  tests/                  unit/ (no LinuxCNC), integration/ (real LinuxCNC + gateway)
ros2/                     ROS side; mounted at /root/cnc_demo in its container
  ros2_ws/src/            10 packages (below)
  job_manager/            FastAPI job store, approval rules, operator command queue
  scripts/                setup.sh, build.sh, env.sh, svc.sh, run_tests.sh
  tests/                  unit/ (incl. labelled mocks), integration/ (bridge, simulation), e2e/
docs/                     architecture, installation, testing, fault handling, limitations, APIs
```

| ROS package | Role |
|---|---|
| `cnc_interfaces`, `cell_interfaces` | messages, services, actions |
| `cnc_bridge` | ROS 2 ↔ gateway; the single mm ↔ m conversion |
| `cell_sim` | Gazebo world, simulated I/O and parts, material-removal model, fault injector |
| `amr_navigation` | Nav2 configuration, map, `amr_server` (navigate, dock, transfer) |
| `workpiece_perception` | camera model, validated work-offset node |
| `inspection_system` | simulated gauge, bounded feedback controller |
| `factory_orchestrator` | the workflow state machine |
| `factory_bringup` | launch files |
| `cell_tools` | `cellctl` CLI, batch runner, RViz markers and menu |

## Prerequisites
- **OS:** Linux host with Docker Engine and the Compose plugin (developed on an x86-64 Ubuntu host). macOS/Windows are untested.
- **CPU/RAM (measured):** the full cell ran on an 8 GB laptop. The ROS side uses about 0.85–0.9 GB RSS headless, LinuxCNC + gateway about 60 MB; the optional GUIs add about 370 MB (Gazebo), 170 MB (RViz2) and 100 MB (AXIS). Several processes are CPU-heavy (Gazebo ≈ 0.5 core, Nav2 ≈ 0.7, world nodes ≈ 0.9), so **4+ cores** are recommended.
- **Disk:** a few GB for the two images (the ROS image with Nav2, Gazebo and RViz2 is the large one).
- **Ports on the host (host networking):** `5200` gateway, `8000` job manager. Port `5005` is used by LinuxCNC's own NML server and must be free.
- **ROS isolation:** all project processes use `ROS_DOMAIN_ID=42` with localhost-only discovery, so other ROS systems on the network are not affected.
- **GUIs (optional):** an X11 display. Gazebo's GUI needs GPU access (`/dev/dri`); everything also runs headless.

## Installation
Full details and troubleshooting: [docs/INSTALLATION.md](docs/INSTALLATION.md).

```bash
# 1. Clone
git clone https://github.com/sahana-arulanandam/autonomous-cnc-demo-factory.git
cd autonomous-cnc-demo-factory

# 2. Optional: match the container user to yours, enable GUIs
cp .env.example .env          # edit CNC_UID/CNC_GID (id -u / id -g) and DISPLAY
xhost +local:                 # only if you want GUIs

# 3. Build and start both containers (they stay idle until you start the cell)
docker compose build
docker compose up -d

# 4. One-time ROS setup inside the ROS container: job-manager venv + colcon build
docker compose exec ros2 /root/cnc_demo/scripts/setup.sh
```

The two containers communicate only over HTTP on `127.0.0.1:5200` (host network). The repository directories are bind-mounted, so edits on the host are seen by the containers. Files created by the ROS container (build output, logs) are owned by root.

## Quick start
Two terminals.

```bash
# Terminal 1 - controller: LinuxCNC (headless; add --gui for AXIS) + gateway
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/start_controller.sh
docker compose exec linuxcnc curl -s http://127.0.0.1:5200/health     # "controller_connected": true

# Terminal 2 - ROS side: Gazebo, Nav2, all nodes, job manager (add gui:=true rviz:=true with a display)
docker compose exec ros2 bash
source /root/cnc_demo/scripts/env.sh
ros2 launch factory_bringup cell.launch.py gui:=false rviz:=false
```

```bash
# Terminal 3 - run one job (about 3 minutes)
docker compose exec ros2 bash
source /root/cnc_demo/scripts/env.sh
ros2 run cell_tools cellctl start                       # a fresh LinuxCNC starts in e-stop: release + reset
ros2 run cell_tools cellctl submit --approve --follow   # nominal job → COMPLETED, ACCEPTED
```

Shut down: `Ctrl-C` the launch, then `docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/stop_controller.sh`, then `docker compose down`.

## Running a job
```bash
ros2 run cell_tools cellctl presets                     # job presets (nominal + fault scenarios)
ros2 run cell_tools cellctl submit                      # nominal job; LinuxCNC validates it, then it waits
ros2 run cell_tools cellctl list                        # job id, status, result
ros2 run cell_tools cellctl approve [JOB_ID]            # human approval (default: oldest waiting job)
ros2 run cell_tools cellctl follow JOB_ID               # live progress
ros2 run cell_tools cellctl show JOB_ID                 # validation, inspection, feedback, metrics
ros2 run cell_tools cellctl cell                        # cell state (orchestrator, CNC, AMR, I/O)
```
- Inspection reports: `ros2/reports/inspection/<job>_<part>.json`; radius corrections: `ros2/logs/corrections.jsonl`.
- Per-job event log: `ros2/logs/jobs/<job_id>/events.jsonl` (state transitions, faults, recoveries, human actions).
- With `rviz:=true`, right-click the green CELL CONTROL box in RViz2 to submit, approve and send operator commands.
- The job manager's HTTP API (`http://127.0.0.1:8000/api/jobs`, …) is documented in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Fault injection
Faults are injected **in the simulated world only**; detection, recovery and escalation are the cell's normal code paths. Run a scenario with `ros2 run cell_tools cellctl submit <preset> --approve --follow`, or combine faults with `--faults '{"door_jam": 2, "tool_wear_add_mm": 0.03}'`.

| Preset | Injection | Expected response | Operator action |
|---|---|---|---|
| `door_jam_1` | door ignores one open request | LinuxCNC `M66` timeout → `FAILED door_open_timeout`; cell retries; recovered | none |
| `door_jam_3` | three jams | 3 attempts, job FAILED `DOOR_JAM` | `cellctl op clear_cell` |
| `nav_block_1` | barrier on the route once | Nav2 fails, cell retries after 2 s, recovered | none |
| `nav_block_persistent` | barrier stays | 3 attempts, job FAILED `NAVIGATION_FAILED` | `clear_cell` |
| `program_abort` | external abort 3 s into machining | `PROGRAM_ABORTED`, part not collected, needs re-approval | `cellctl approve` |
| `estop` | external e-stop button 3 s into machining | LinuxCNC ESTOP → `SAFE_STOP`; reset refused while pressed | `op release_estop_button`, `op reset_safe_stop`, `approve` |
| `probe_miss` | no probe surface | `G38.2` error → `PROBE_FAILED`, G54 unchanged | `clear_cell` |
| `camera_invalid` | camera reports an invalid estimate | offset refused → `LOCALIZATION_FAILED`, G54 unchanged | `clear_cell` |
| `tool_wear` | true cutter radius −0.04 mm (persists) | part oversize → REJECT + bounded radius correction; two rejects in a row → `SAFE_STOP` | `op replace_tool`, `op reset_safe_stop` |
| `measurement_bias` | gauge +0.5 mm | large deviation → `SAFE_STOP`, no correction | `op reset_safe_stop` |
| `measurement_invalid` | gauge flags its reading invalid | part quarantined, no correction | none |

More: [docs/FAULT_HANDLING.md](docs/FAULT_HANDLING.md).

## Testing
Tests are named by tier. **Mocks exist only in the unit tiers** and are labelled as mocks; every integration tier talks to a real LinuxCNC. Exact preconditions: [docs/TESTING.md](docs/TESTING.md).

| Tier | Command | Needs | Last result |
|---|---|---|---|
| Controller unit | `docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/run_tests.sh unit` | nothing | 12/12 |
| Controller integration + restart regression | `… run_tests.sh all` | controller running, ROS world **stopped** | 24/24, PASS |
| ROS unit (incl. labelled mock gateway, architecture rules) | `docker compose exec ros2 /root/cnc_demo/scripts/run_tests.sh unit` | nothing | 27/27 |
| ROS bridge integration | `… run_tests.sh bridge` | controller + `svc.sh start bridge` only | 11/11 |
| Simulation | `… run_tests.sh sim` | controller + `svc.sh start bridge sim` | 4/4 |
| End-to-end (14 scenarios, ≈40 min) | `… run_tests.sh e2e` | controller + `svc.sh start all`, cell IDLE | 14/14 |
| Batch evaluation | `ros2 run cell_tools batch [--mix nominal,door_jam_1 --repeat 3]` | full cell | see below |

## Reports and metrics
`ros2 run cell_tools batch` submits a mix of jobs, performs the required operator actions as a **labelled simulated operator**, and writes `ros2/reports/batch_<time>.{json,md}` computed from the per-job event logs. A real 15-job run is in [docs/reports/](docs/reports/batch_20261202_012037.md):

| Metric | Value |
|---|---|
| jobs completed / failed | 12 / 3 (the three designed escalations) |
| parts accepted / rejected | 7 / 5 |
| fault incidents / auto-recovered / escalated | 18 / 2 / 7 |
| average cycle (completed / fault-free) | 189.3 s / 186.9 s |
| average machining / AMR travel / inspection | 25.3 s / 110.2 s / 3.0 s |

The 58 % pass rate of inspected parts reflects the deliberately faulty scenario mix (five scenarios are designed to fail inspection), not process capability.

## Known limitations
- **Simulated hardware:** no drives, spindle, sensors or robot are connected. LinuxCNC runs a simulator configuration with loop-back motors on a non-real-time kernel.
- **Safety:** the e-stop is a functional HAL chain in software, not a safety-rated circuit.
- **Modelled perception and metrology:** the camera, probe surface, material removal and gauge are models with configurable noise, not image processing or measurement.
- **Localization:** the AMR uses ground-truth odometry; it has no lidar and detects obstacles only by failing to progress.
- **Process scope:** one cutting tool plus the probe; outside-profile programs for the material model; after an abort or e-stop the program reruns from the start.
- **No authentication** on the gateway or job manager (they bind to localhost).

Full list and what would change for hardware: [docs/LIMITATIONS.md](docs/LIMITATIONS.md).

## Roadmap
Not implemented; possible next steps:
- Hardware path: Mesa/EtherCAT drives on PREEMPT_RT, a hard-wired safety chain, real door/chuck sensors on the same I/O pins, a calibrated touch probe.
- Robot: lidar, AMCL/SLAM, collision monitor, Nav2 docking with a detected dock, multiple AMRs and buffer stations.
- Quality: real metrology through the same report schema, SPC on the correction log, tool-life management.
- Operations: authentication and TLS, a database for jobs, MES integration, resume-from-line after interruptions.

## Contributing and security
See [CONTRIBUTING.md](CONTRIBUTING.md) and [SECURITY.md](SECURITY.md).

## License
[MIT](LICENSE) © 2026 Sahana Arulanandam.
