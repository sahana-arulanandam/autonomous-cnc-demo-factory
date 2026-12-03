# Engineering Decisions

Format: Problem · Options · Decision · Why · Limitations. Status is **Accepted** (verified), **Proposed** (awaiting approval or verification), or **Superseded**.

---

## D-001 Run LinuxCNC headless with a display stub — Accepted
- **Problem:** Need LinuxCNC running without a GUI on an 8 GB laptop, scriptable from a start script. No Xvfb.
- **Options:** (a) AXIS on host X11; (b) install Xvfb + AXIS; (c) `DISPLAY = dummy` (blocks on `read` from stdin, so it exits immediately when there is no tty); (d) `DISPLAY = <custom executable>` that waits for SIGTERM.
- **Decision:** (d) a tiny hold script as `[DISPLAY]DISPLAY`. Always launch with `DISPLAY` unset.
- **Why:** Verified in `/usr/bin/linuxcnc` (`case *` runs any executable with `-ini`). No new packages, no X dependency, and shutdown is a SIGTERM to one PID.
- **Limitations:** No operator GUI. Debugging uses `halcmd`/`halshow` or a temporarily launched AXIS (`scripts/debug_axis.sh`, later).

## D-002 Gateway = stdlib HTTP server inside the LinuxCNC container — Accepted (Phase 1)
- **Problem:** ROS must not touch `linuxcnc`/`hal` Python internals (spec rule 5). The gateway must run where those modules exist (Python 3.13, Debian), and ROS runs Python 3.12 on Ubuntu.
- **Options:** (a) FastAPI in the LinuxCNC container (needs pip install into Debian's system Python or a venv); (b) stdlib `ThreadingHTTPServer` + JSON; (c) ZeroMQ/gRPC.
- **Decision:** (b). JSON over HTTP on **`127.0.0.1:5200`** (5005 is LinuxCNC's own NML TCP port). One process owns `linuxcnc.stat/command/error_channel`. World-side inputs go through HAL signals (D-005).
- **Why:** Zero new dependencies in the controller container. HTTP is trivially testable with `curl`. The gateway is small (≈15 endpoints).
- **Limitations:** Hand-written request validation, no auto-generated OpenAPI. Documented in `docs/GATEWAY_API.md`.
- **Rules:** All LinuxCNC commands are serialised by one lock. Every mutating endpoint has an explicit timeout and returns only after **confirming** the resulting `stat` (e.g. `g5x_offset` read back after `G10`, `dout` read back after `M64`). It never reports success because a command was merely sent.

## D-003 Separate code per runtime environment — Accepted
- **Decision:** controller-side code (`linuxcnc/`) and ROS-side code (`ros2/`) are separate trees, each mounted into its own container (`/home/cnc/cnc_demo` and `/root/cnc_demo`). They share nothing at run time except HTTP on port 5200.
- **Why:** different OS and Python versions (Debian 13 / Python 3.13 for LinuxCNC, Ubuntu 24.04 / Python 3.12 for ROS 2 Jazzy), and one explicit integration boundary.

## D-004 Own LinuxCNC configuration, not the stock `sim.axis` — Accepted
- **Decision:** New config `linuxcnc/config/cnc_demo.ini` + HAL files, mm units, 3 axes (XYZ, trivkins), `num_dio` sized from the I/O map, motor loop-back like `core_sim.hal`.
- **Why:** the stock simulator configurations stay untouched, and ours needs probe/I/O HAL that the stock sim doesn't have.

## D-005 World-side digital inputs via writer-less HAL signals — Accepted (revised in Phase 1)
- **Problem:** M66 must wait on an input that reflects Gazebo state (door sensor, chuck clamped, part present).
- **Options:** (a) `sim_pin`/`halcmd sets` called per update (process spawn per write); (b) userspace HAL component in the gateway process, pins netted to `motion.digital-in-NN`; (c) halui.
- **Revised decision:** Neither (a) nor (b). (b) was rejected because LinuxCNC's shutdown runs `halcmd unload all`, which SIGTERMs every userspace component's owner process, so the gateway would be killed with LinuxCNC. Instead, `run/generated/io.hal` declares one signal per input (`net cnc-in-<name> => motion.digital-in-NN`) with **no writer**, and the gateway sets it with `halcmd sets` (~10 ms; inputs change rarely). Confirmed by reading `stat.din`.
- **Single source of truth:** `config/io_map.yaml`. At start it generates `io.hal` (signals) and `io_map.ngc` (`o<io_map>` sets `#<_io_<name>>` pin numbers and `#<_t_<name>>` timeouts for G-code). The gateway serves it at `GET /io/map` for ROS. No pin number appears anywhere else.
- **Flow:** G-code `M64 P0` → `motion.digital-out-00` → gateway status → ROS bridge `/cnc/io/outputs` → sim I/O node commands the Gazebo door joint → Gazebo joint state → sim I/O node decides "door open sensor" → bridge → gateway `POST /io/inputs` → `cnc_world.door_open` → `motion.digital-in-00` → `M66 P0 L3 Q<timeout>` continues, or times out with `#5399=-1`.
- **Limitations:** Round-trip latency is ~100 ms (HTTP poll at 10–20 Hz), which is fine for doors and chucks. It's not a realtime safety path.

## D-006 Simulated touch probe computed in HAL servo thread — Accepted (Z), Proposed (XY)
- **Problem:** G38.2 must run inside LinuxCNC with a probe input derived from probe/workpiece geometry, deterministically.
- **Options:** (a) Python thread polling `stat` and writing a HAL pin (**tried in Phase 0, failed to trip**, and non-RT anyway); (b) stock `comp` component in the servo thread comparing `joint.N.pos-fb` with a "surface" pin set from the world model.
- **Decision:** (b). `comp.in0 = tool Z feedback (joint.2.pos-fb)`, `comp.in1 = surface Z in machine coordinates` → `comp.out = in1 > in0` → `motion.probe-input`. The gateway sets `in1` from the **true** simulated workpiece pose. That pose is the world truth and is independent of the camera estimate.
- **Why:** Contact is evaluated every 1 ms servo period inside the controller, so the probe result is a real LinuxCNC G38.2 result. Verified: surface −12.000 → probed −12.0028 at F100.
- **Limitations:** Probe stylus is treated as a point (no ball radius). Accuracy is limited by servo-period × feed. XY edge probing needs one `comp` per axis plus `or2`, to be done in Phase 5.
- **Gotcha:** `comp.out` is true when **in1 > in0**. Phase 0 had it inverted.

## D-007 Probe-failure detection must not rely on `#5070` alone — Accepted
- **Finding:** After a failed G38.2, `#5070` keeps its previous value (observed `1`).
- **Decision:** Probe failure = G38.2 error on the error channel **and/or** program ends in error state. Where the program needs to branch, use `G38.3` and test `#5070` immediately (G38.3 sets it to 0 on no contact). The gateway reports `probe_result` from `stat.probe_tripped/probed_position` plus error-channel text.

## D-008 CNC joint states come from controller feedback; Gazebo axes are kinematic followers — Proposed
- **Decision:** The bridge publishes `/cnc/joint_states` from gateway `joint_actual_position` (LinuxCNC feedback). A sim node forwards them to Gazebo `JointPositionController` commands on prismatic joints. Gazebo **never** computes CNC motion.
- **Coordinate difference (to document):** LinuxCNC machine coordinates are in mm with origin at home. Gazebo joints are in metres with joint zero at the model's home pose. So `q_gz = sign · pos_mm / 1000`, with per-axis sign/offset in `configs/cnc_kinematics.yaml`.
- **Limitations:** Visual representation is sampled at 10–20 Hz. Collision between tool and stock isn't simulated physically.

## D-009 Job manager is separate from ROS; orchestrator pulls work over HTTP — Proposed
- **Problem:** The operator interfaces need job storage and approval. Orchestration must live in one place (spec §5).
- **Options:** (a) FastAPI embedded in the rclpy orchestrator node; (b) FastAPI job manager (no ROS) plus orchestrator node talking to it over HTTP.
- **Decision:** (b). Job manager stores jobs as JSON files and G-code files on disk (no database). The orchestrator claims approved jobs and posts state, events, results and faults back. The UI reads cell status (CNC/AMR) via the orchestrator's posts.
- **Dependency:** FastAPI + uvicorn in a project venv inside the ROS container (approved; see D-036).

## D-010 Navigation: Nav2 with static map; localization approach — Proposed
- **Options:** (a) Gazebo `gpu_lidar` + AMCL (needs Ogre2 rendering headless on Iris Xe: extra RAM/CPU and a risk); (b) Diff-drive odometry from Gazebo (perfect in sim) + static `map→odom` transform, static-layer-only costmaps.
- **Decision:** Start with (b) for Phase 4. Try (a) as an upgrade only if the RAM budget allows. Controller: Regulated Pure Pursuit. Planner: NavFn. Nav2 launched with composition (single container process) to save RAM.
- **Honesty note:** (b) is a documented simplification: localization is assumed, not estimated.

## D-011 Docking — Proposed (needs Phase 4 verification)
- `opennav_docking` is installed. Whether its non-charging dock plugin works with a static dock pose without an external detector **has not been verified**. Fallback: custom `Dock` action (Nav2 goal to staging pose → straight-line approach on odom → verify final pose within tolerance and contact/"docked" sensor).

## D-012 Loader and part transfer are kinematic — Proposed
- Gazebo `DetachableJoint` system (available) attaches stock to AMR, loader or chuck. The loader is a 1-DOF prismatic arm driven by a joint position controller. No grasp physics.

## D-013 Camera localization is a deterministic sensor model — Proposed
- Reads the true stock pose from Gazebo (`PosePublisher`). Applies a configurable bias plus seeded noise and a validity/confidence model. Publishes `PoseWithCovarianceStamped` in `fixture` frame with TF2. No rendering, no CV.
- It isn't metrology: the probe (D-006) establishes Z, and inspection is separate.

## D-014 Feedback correction strategy — Proposed (verify in Phase 5)
- **Candidate:** Cutter-radius **wear** compensation on the outside-profile pass (G41/G42). A measured profile width error δ (mm, measured − nominal) → tool radius adjustment ΔR = δ/2 via `G10 L1 P<tool> R<r+ΔR>`, bounded per step (e.g. |ΔR| ≤ 0.05 mm) and cumulative (≤ 0.2 mm).
- **Distinction kept explicit:** Work offset (G54, where the part is) ≠ tool geometry offset (nominal tool size/length) ≠ wear compensation (drift of that tool over use). LinuxCNC 2.9's mill tool table has no separate wear column. Whether we model wear as a tracked delta on top of a recorded nominal radius, written via G10 L1, **is to be verified in Phase 5**.
- **Measurement realism:** Inspection derives part dimensions from the **toolpath LinuxCNC actually executed** (sampled controller positions ± tool radius) plus configurable injected process deviation. So a correction applied in LinuxCNC really changes the next measurement.

## D-015 ROS isolation — Proposed
- All project ROS processes set `ROS_DOMAIN_ID=42` and `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`. This avoids cross-talk with other projects (`.bashrc` uses 34) and other host-network containers.

## D-016 Process management without `pkill -f` — Accepted
- Shared host PID namespace means pattern kills can hit the caller (observed twice: exit 144). Start scripts write PID files and stop by PID; LinuxCNC is stopped by SIGTERM to its display stub.

---
## Phase 1 decisions

## D-017 Normal-completion marker `o<cnc_end>` — Accepted
- **Problem:** "Interpreter idle, no error" is true both for a finished program and for an aborted one (e.g. an abort from another client). The spec requires detecting LinuxCNC aborts.
- **Options:** (a) compare the last executed line with the file length (unreliable with subroutines); (b) a program-end marker emitted *after* motion has truly completed.
- **Decision:** (b). `o<cnc_end>` runs `M66 P0 L0`, a queue buster that stops interpreter read-ahead until queued motion is done, then `(DEBUG, CNC_PROGRAM_END)`. Validation rejects programs that never reach it.
- **Verified:** The marker arrives at the moment X reaches its final position, and never after an abort.
- **Limitation:** Job programs must call it. The validator enforces this.

## D-018 Program validation = rs274 standalone interpreter — Accepted
- **Problem:** The spec forbids a Python G-code parser posing as LinuxCNC validation, and a run on the live controller isn't a safe dry run.
- **Decision:** `rs274` (same rs274ngc library as milltask) with our INI, the live G54/G92 seeded into a temp `.var`, and the tool table. `HOME` is set to a temp dir. Its canonical output is post-processed for joint extents and soft-limit checks.
- **Limitations:** See GATEWAY_API.md: no probe contact, no live M66, arcs bounded conservatively, G54 with zero rotation only.

## D-019 Run lifecycle owned by a monitor thread; commands confirmed from stat — Accepted
- **Problem:** `wait_complete()` semantics differ per command.
- **Decision:** Commands confirm from observable state (`interp_state`, `paused`, `task_state`, `dout`, `g5x_offset`, tool table). The monitor thread (20 Hz) drains the error channel into a sequence-numbered buffer and assigns each message to the active run. That gives the run states COMPLETED / FAILED (+`fault_code` from `CNC_FAULT`) / ABORTED / TIMEOUT / ESTOPPED / DISCONNECTED.
- **Threading:** One command lock. A separate `stat` object for each of: monitor, commands, on-demand status, world I/O. The world I/O path doesn't take the command lock, so sensors can change while an MDI waits in M66.

## D-020 One gateway process per LinuxCNC session; per-process liveness — Accepted
- **Problems:** A stale tool-data mmap across sessions, and frozen NML data after milltask death.
- **Decision:** On session loss, the gateway `execv`s itself (same PID). Each monitor cycle checks that the milltask, io and linuxcncsvr PIDs (matched by name + INI path) are alive.
- **Limitation:** Liveness, not hang detection. A live but wedged milltask would only show up as command timeouts.

## D-021 External e-stop in the HAL enable chain — Accepted
- `iocontrol.0.emc-enable-in = user-enable-out AND cnc-estop-ok` (`and2` in the servo thread). `/sim/estop` drops `cnc-estop-ok`, so LinuxCNC itself goes to ESTOP, as with a wired e-stop chain. `/machine/estop` is the software e-stop. **Not a certified safety function.**

## D-022 Machine and part frame conventions — Accepted
- Machine: home X0 Y0 Z0 (spindle up), Z down negative, travel X/Y ±150, Z −200..0 mm.
- G54 default (`config/cnc_demo.var.default`): X −20, Y −15, Z −160. That's stock corner and top at nominal fixture placement. Programs use work Z0 = stock top.
- Tools: T1 6 mm end mill, length 50. T99 touch probe, length 60. Cutter compensation (G41) uses the tool table diameter.
- Probe comparator threshold = true stock-top machine Z + probe length (it compares spindle-nose joint Z).

## D-023 Tests may play the physical world only through the gateway's simulation endpoints — Accepted
- In Phase 1 there's no Gazebo yet. The integration tests' `WorldResponder` reacts to LinuxCNC outputs and sets the door and chuck sensors via `/io/inputs`. LinuxCNC's M64/M66 logic is real. Labelled as such in the tests. Gazebo nodes take over this role in Phase 3.

---
# Phase 2

## D-024 cnc_bridge threading and failure semantics — Accepted
- **Problem:** HTTP calls must not block the ROS executor, and communication failures must be visible rather than silent.
- **Options:** (a) timer callbacks doing HTTP; (b) a dedicated poll thread plus reentrant callback groups; (c) asyncio HTTP. (c) adds a dependency (aiohttp/httpx are not installed).
- **Chosen:** (b).
  - A dedicated thread polls `GET /status` at 20 Hz and publishes status, joint states and I/O.
  - Services and the RunProgram action run in a `ReentrantCallbackGroup` on a `MultiThreadedExecutor` (4 threads). Every HTTP call has a timeout.
  - `diagnostic_updater` only reads cached state.
- **Semantics:**
  - "Unreachable" is declared only after 3 consecutive failed polls. One stalled poll on a loaded host is a warning, not a fault.
  - Joint states and I/O are **not** published while the controller is disconnected, so stale data never looks live.
  - Only one RunProgram goal at a time; others are rejected.
  - Cancel → gateway `/program/abort` → result `ABORTED`, goal status CANCELED.
  - The gateway unreachable for `run_lost_timeout_s` (5 s) during a run → `BRIDGE_ERROR`.
  - Run timeouts are enforced by the gateway (`TIMEOUT`), not duplicated in ROS.
- The bridge never sequences the workflow.

## D-025 Joint-state convention (controller ↔ ROS ↔ Gazebo) — Accepted
- `/cnc/joint_states` = `stat.joint_actual_position` (LinuxCNC feedback) ÷ 1000.
  - Same sign and zero as LinuxCNC machine coordinates: home = 0, Z negative downward.
  - Names: `cnc_x_joint`, `cnc_y_joint`, `cnc_z_joint`. Frame `cnc_base`.
- No ROS-side trajectory or interpolation. Phase 3 Gazebo prismatic joints must use the same axes, sign and zero, so no further transform is needed. Any difference has to be documented there.
- mm ↔ m conversion exists in exactly one module: `cnc_bridge/convert.py`.

## D-026 World-side sensor writes go through the bridge — Accepted
- `/cnc/sim/set_inputs` (SetSimInputs, **simulation only**) wraps gateway `/io/inputs`. The Phase 3 cell_sim nodes will use it, not HTTP, so `cnc_bridge` stays the only ROS↔gateway connector. Pin numbers still live only in `io_map.yaml`; ROS uses names.

## D-027 Diagnostics describe current health, not history — Accepted
- `cnc_bridge: gateway`: OK, WARN if slow (> ½ poll timeout), ERROR if no answer for more than 1 s or if the poll thread has died.
- `cnc_bridge: controller`: ERROR on disconnected or e-stop, WARN when not ON or not homed, STALE without fresh data.
- A failed last run is reported on `/cnc/program_state`, not as a lasting diagnostics WARN. Found by test_10: a stale WARN hid the fact that the machine was ready.

---
# Phases 3–6

## Status updates to Phase 0 proposals
- **D-008 → Accepted.** Gazebo axes follow `/cnc/joint_states` via `JointPositionController` (velocity mode). Measured agreement after a move: < 0.2 mm (test_sim_cell test_01).
- **D-010 → Accepted.** Ground-truth odometry (`OdometryPublisher`, origin = world origin, verified) + identity `map→odom` + static-layer costmaps. No laser, no AMCL. Localization is **assumed**, not estimated.
- **D-011 → Resolved as fallback** (D-031). `opennav_docking` is not used.
- **D-012 → Accepted, revised** (D-032): parts are moved with `set_pose`, not `DetachableJoint`.
- **D-013 → Accepted** (D-037). **D-014 → Accepted** as D-030.

## D-028 Simulated world = 4 nodes in one process, driven by a per-job fault plan — Accepted
- `cell_sim` runs `cnc_follower`, `machine_io_sim`, `part_world` and `fault_injector` in one rclpy process. Each rclpy process costs about 85 MB.
- Fault injection is deterministic and **simulation only**. The job spec carries `sim_faults`, and the orchestrator publishes them once per job on latched `/sim/fault_plan`. World nodes create the *physical* condition: a door that doesn't move, a barrier on the route, no probe surface, extra tool wear, a pressed button, an external abort, a gauge bias. They never tell the orchestrator what happened, so detection is the cell's own.

## D-029 Physics step 10 ms; joint states throttled to 25 Hz — Accepted
- Gazebo publishes `/clock` and joint states every physics step. At 4 ms (250 Hz) the sim-time Nav2 nodes and the Python consumers burned more than a core each.
- 10 ms is enough for the diff drive and the kinematic joints. The `topic_tools throttle` C++ nodes feed Python at 25 Hz.

## D-030 Feedback correction = bounded cutter-radius (G10 L1 R) on T1 — Accepted
- **Model:** outside-profile boss width = nominal + 2·(R_table − R_true). Width and length deviations that agree (|dw − dl| ≤ 0.03 mm) are attributed to cutter radius: ΔR = −δ/2. ΔR is clamped to ±0.03 mm per part and to ≤ 0.15 mm cumulative from the nominal 3.0 mm. It is written through the bridge and read back.
- **Not touched:** work offsets (localization owns them), tool length, anything else.
- **Rules:**
  - In tolerance → accept, with a small correction only outside a 0.02 mm deadband.
  - Out of tolerance → reject + bounded correction.
  - Above 0.25 mm → SAFE_STOP, no correction.
  - 2 rejects in a row → escalate (SAFE_STOP).
  - Invalid inspection → quarantine, never corrects; 2 in a row → escalate.
  - Cumulative limit reached → escalate ("replace tool").
- **Assumptions:** wear behaves like a smaller effective radius, and deflection, runout and thermal effects are absent. LinuxCNC 2.9's mill tool table has no separate wear column, so the correction modifies the radius entry and the controller tracks the nominal value (`nominal_radius_mm`).

## D-031 Docking = Nav2 to staging + straight-line approach on odometry + pose check — Accepted
- `opennav_docking` would need a dock plugin and a detection source. This cell has no sensors.
- `amr_server/dock`: rotate, then drive to the dock pose with a P-controller on ground-truth odometry, align yaw, and verify ≤ 30 mm / 0.05 rad. Measured: 4–9 mm, 0.4–0.6°.
- Undock reverses to staging. Navigation won't start while docked; undock won't run with the loader extended.

## D-032 Part transfer is kinematic, with interlocks — Accepted
- The loader is a visual prismatic slide on the AMR. At full stroke, `part_world` moves the part model (`set_pose`) and the part follows the AMR at 10 Hz while carried.
- **Real interlocks**, checked by `amr_server`: docked at the right station; at the CNC, LinuxCNC's `door_is_open` AND `chuck_released` inputs. Verified: a transfer with the door closed returns `INTERLOCK`.

## D-033 Machined geometry comes from the toolpath LinuxCNC executed — Accepted
- `part_world` records `/cnc/joint_states` while the true tool tip is below the true stock top (true tool length and radius from the world model). It derives boss width, length, depth and centre offset (`cell_sim/geometry.py`, unit-tested).
- So a G41 radius change or a G54 change in LinuxCNC really changes the next part. Inspection = this truth + seeded gauge noise + injected bias. **Not a cutting simulation; not metrology.**

## D-034 Probe input gated by the probe tool in HAL — Accepted
- `motion.probe-input = (comparator) AND (iocontrol.0.tool-number ∈ [CNC_DEMO]PROBE_TOOL_MIN..MAX)`, all in the servo thread.

## D-035 Orchestrator = explicit state machine with a transition table — Accepted
- States are exactly the spec's (§5). `ALLOWED` lists legal transitions, and an illegal transition raises (→ FAULT).
- Step handlers call capability actions and services, each with a timeout and e-stop supervision.
- **Faults:**
  - `CellFault(code, needs)`: bounded retries where configured (navigation 3, door 3). Then the job is FAILED and the cell waits for an operator `clear_cell`; in simulation the operator removes the part.
  - Program abort → `NEEDS_REAPPROVAL`, resumes at MACHINING after a human re-approves.
  - `SafeStop`: any e-stop, or a feedback escalation. Requires the button released plus `reset_safe_stop` (machine enable confirmed); a job interrupted in MACHINING then needs re-approval.
- Operator commands reach the orchestrator through the job manager queue. Commands that aren't valid in the current state are logged and ignored.

## D-036 Job manager: FastAPI, JSON files, LinuxCNC validation before approval — Accepted
- Job spec checks (name, size, template, fault keys and types) happen at submit. G-code is validated by **LinuxCNC's rs274** (via bridge → gateway) before a human can approve. Approving an unvalidated job is refused (409).
- Statuses: SUBMITTED → VALIDATING → AWAITING_APPROVAL | INVALID → APPROVED → IN_PROGRESS → COMPLETED (ACCEPTED / REJECTED_PART) | FAILED | NEEDS_REAPPROVAL.

## D-037 Camera = deterministic sensor model; G54 via TF2 with bounds — Accepted
- **TF:** `map → cnc_machine` (spindle home) `→ fixture_nominal` (nominal G54 corner).
- **Camera:** truth + configurable bias + seeded noise (σ 0.05 mm), confidence and validity, published in `fixture_nominal`.
- **Offset node:** requires an estimate that is fresh (≤ 2 s), valid and confident (≥ 0.8); |XY correction| ≤ 3 mm and |yaw| ≤ 0.5° (rotation isn't compensated). It transforms into `cnc_machine` with TF2 and writes G54 X/Y = the measured corner.
- **Probe:** sets G54 Z = current + probed Z, with |Z| ≤ 1 mm.
- Invalid measurements never reach the controller.

---
# Phases 7–8 (and GUI operation)

## D-038 One INI, two display modes (headless hold script or AXIS) — Accepted
- `[DISPLAY]DISPLAY = scripts/display.sh`; `start_linuxcnc.sh --gui` writes `run/display_mode = axis`. The gateway keeps checking that LinuxCNC runs *our* INI, so there is no second config to drift.

## D-039 Run outcomes come from status outputs, not from the message channel — Accepted
- `io_map.yaml` `status_outputs.program_end` (digital) and `status_analog.fault_code` / `probe_z` (analog), plus `fault_codes`.
- G-code writes them; the gateway resets them before each run and reads `stat.dout`/`stat.aout`.
- Messages are drained at 100 Hz, as detail only.
- Mode changes and MDI sends have bounded retries for GUI mode contention.

## D-040 Operator interfaces = RViz menu + CLI, both through the job manager (web UI removed, D-044) — Accepted
- `rviz_commander` (interactive marker menu), and `cellctl` (`ros2 run`) both call the same job-manager API, so approvals and operator commands are recorded identically, with the operator's identity (`rviz`, `cli`). The web UI was removed later (D-044).
- RViz has no goal-pose tool: robot goals must come from the orchestrator.

## D-041 Batch evaluation with a labelled simulated operator — Accepted
- `ros2 run cell_tools batch` drives real jobs. Human-only steps (approval, re-approval, clear, e-stop release and reset, tool replacement) are performed by a *simulated operator*, logged, and counted as **escalations**, not automatic recoveries.
- Metrics are computed only from job-manager event records.

## D-042 Startup = one command per container — Accepted
- Each side starts with one command inside its container:
  - `start_controller.sh [--gui]` (trixie);
  - `ros2 launch factory_bringup cell.launch.py [gui:= rviz:= record:=]` (jazzy);
  - the containers themselves are started with Docker (`docker compose up -d`).
- `svc.sh` remains for background services used by tests.

## D-043 milltask exit-status wrapper — Accepted
- `[TASK]TASK = scripts/task_wrapper.sh` runs milltask as a child and logs exit code and signal. The launcher still stops TASK by name (`pidof -x milltask`), which reaches the child.

## D-044 Web UI removed — Accepted
- Operators use the CLI (`cellctl`) and RViz2 only. `job_manager/static/` and the `GET /` route were deleted. The job manager stays: it is the HTTP API (job store, approval gate, operator queue) behind both interfaces, and the orchestrator polls it. Nothing else changed.
