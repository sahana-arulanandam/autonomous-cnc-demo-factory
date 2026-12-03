# Architecture

## Principles
1. **LinuxCNC is the only G-code interpreter and CNC motion source.** Programs are validated and executed by LinuxCNC; nothing on the ROS side parses G-code or generates axis trajectories.
2. **One integration boundary.** Only `linuxcnc/gateway/` imports `linuxcnc` or `hal`. Everything else talks HTTP to the gateway. A unit test (`ros2/tests/unit/test_source_rules.py`) enforces this.
3. **Confirm, don't assume.** The gateway reports success only after reading the resulting controller state back (offsets, tool table, outputs, task state).
4. **Orchestration lives in one node.** Other nodes expose actions/services and report results; only `factory_orchestrator` sequences the workflow.
5. **Honest simulation.** Every component is labelled controller-executed, physically simulated, or modelled ([SIMULATION.md](SIMULATION.md)).

## Runtime layout
| Container | Image | Contents | Mount |
|---|---|---|---|
| `linuxcnc` | Debian 13 + LinuxCNC 2.9.4 uspace | LinuxCNC (milltask, motion, HAL), gateway (stdlib HTTP :5200) | `linuxcnc/` → `/home/cnc/cnc_demo` |
| `ros2` | ROS 2 Jazzy + Nav2 + Gazebo Harmonic | all ROS nodes, Gazebo, job manager (:8000) | `ros2/` → `/root/cnc_demo` |

Both use host networking. The only cross-container traffic is HTTP from `cnc_bridge` to the gateway on `127.0.0.1:5200`. ROS 2 traffic uses `ROS_DOMAIN_ID=42` with localhost-only discovery.

## Components
| Component | Responsibility |
|---|---|
| LinuxCNC config (`linuxcnc/config`) | 3-axis mill (XYZ, mm), soft limits, HAL: motor loop-back, e-stop AND chain, tool-gated probe comparator, digital/analog I/O |
| G-code subroutines (`linuxcnc/programs/subs`) | door/chuck handshakes (`M64/M65` + `M66` timeout + fault code + abort), probing, completion marker `o<cnc_end>` |
| Cell programs (`linuxcnc/programs/cell`) | load, secure, probe, unload, close door: each a short LinuxCNC program |
| Gateway (`linuxcnc/gateway`) | HTTP API, command serialisation, read-back confirmation, run lifecycle and outcome classification, `rs274` validation, liveness checks, restart recovery ([GATEWAY_API.md](GATEWAY_API.md)) |
| `cnc_bridge` | ROS interfaces for the gateway; the single mm ↔ m conversion; diagnostics |
| `job_manager` | job store (JSON files), status rules (only a human approves, rejects or cancels; approval only after successful LinuxCNC validation), operator command queue, cell-state cache |
| `factory_orchestrator` | state machine, retries, faults, safe stop, metrics, structured event logs |
| `amr_navigation` | Nav2 config and map; `amr_server`: navigate to stations, dock/undock, part transfer with interlocks |
| `workpiece_perception` | camera sensor model; offset node that validates estimates and writes G54 via the bridge |
| `inspection_system` | simulated gauge and reports; bounded tool-radius feedback |
| `cell_sim` | Gazebo world; I/O simulation (door, chuck, sensors), part tracking and material-removal model, fault injector |
| `cell_tools` | `cellctl`, batch runner, RViz markers and operator menu |

## Command flow (one job)
1. `cellctl submit` (or the RViz menu) → job manager stores the job as `SUBMITTED`.
2. The orchestrator polls `GET /api/orchestrator/next`, calls `/cnc/validate_program` (gateway uploads the program and runs `rs274`), and sets `AWAITING_APPROVAL` or `INVALID`.
3. A human approves → orchestrator runs the flow: `FETCHING_STOCK → NAVIGATING_TO_CNC → DOCKING → LOADING → LOCALIZING → PROBING → MACHINING → COLLECTING → NAVIGATING_TO_INSPECTION → INSPECTING → FEEDBACK → DELIVERING → COMPLETED`.
4. Every CNC step is a LinuxCNC program run through `RunProgram`; every robot step an AMR action; offsets and tool corrections go through validated services that end in gateway read-backs.

## Data flow
- **Controller → ROS:** `/cnc/status`, `/cnc/joint_states` (LinuxCNC joint feedback, m), `/cnc/io_state`, `/cnc/program_state` (bridge polls the gateway at 20 Hz).
- **ROS → Gazebo:** CNC joint states drive the kinematic CNC axes; door/chuck outputs drive Gazebo joints.
- **Gazebo → controller:** simulated sensors (door open/closed, chuck clamped/released, part present) → `/cnc/sim/set_inputs` → gateway → HAL → `motion.digital-in-NN`, where LinuxCNC's `M66` sees them. The true stock height → probe comparator threshold.
- **Pins:** all I/O pin numbers and fault codes live only in `linuxcnc/config/io_map.yaml`; the gateway serves it at `GET /io/map`.

## State management
- **Orchestrator states:** the happy path above plus `FAULT` and `SAFE_STOP`, reachable from any active state. Transitions are checked against an explicit table; an illegal one becomes `INTERNAL_ERROR` and a fault, never an undefined state.
- **Job statuses (job manager):** `SUBMITTED → VALIDATING → AWAITING_APPROVAL → APPROVED → IN_PROGRESS → COMPLETED | FAILED | NEEDS_REAPPROVAL`, plus `INVALID`, `REJECTED`, `CANCELLED`.
- **Persistent state:** jobs (`ros2/job_manager/data/`), feedback counters (`ros2/run/feedback_state.json`), LinuxCNC variables and tool table (`linuxcnc/run/`, reset from defaults on start unless `--keep-state`).

## Job manager HTTP API (port 8000)
| Method | Path | Purpose |
|---|---|---|
| POST | `/api/jobs` | create a job (template or program text, optional `sim_faults`) |
| GET | `/api/jobs`, `/api/jobs/{id}` | list, detail |
| POST | `/api/jobs/{id}/do/{approve,reject,cancel}` | human actions (409 if not allowed in the current status) |
| GET | `/api/templates` | program templates |
| POST | `/api/operator/{command}` | queue `clear_cell`, `reset_safe_stop`, `press_estop_button`, `release_estop_button`, `replace_tool` |
| GET/POST | `/api/cell` | latest cell state |
| GET | `/api/orchestrator/next`, `/api/operator/commands`; POST `/api/jobs/{id}/update`, `/event` | used by the orchestrator |

Design rationale for individual choices: [DECISIONS.md](DECISIONS.md).
