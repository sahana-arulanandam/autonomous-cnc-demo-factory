# LinuxCNC Controller Gateway — API Reference (v1.0)

The gateway is the **only** integration boundary to LinuxCNC. It runs in the LinuxCNC container (`linuxcnc/gateway/`, mounted at `/home/cnc/cnc_demo/gateway/`), is pure Python stdlib, and listens on **`http://127.0.0.1:5200`**. Both containers use host networking, so ROS reaches it on localhost.

> Port 5005 is **not** available: LinuxCNC's `linuxcncsvr` serves NML over TCP on `0.0.0.0:5005`.

## Conventions
- JSON in, JSON out. Success: `{"ok": true, "result": {...}}`. Failure: `{"ok": false, "error": {"code", "message", "details"}}`.
- HTTP status: `400` invalid request, `404` not found, `409` refused by controller state (e-stop, busy, not homed, command failed), `413` body too large, `500` internal/HAL error, `503` LinuxCNC not connected, `504` timeout.
- **Confirmed results.** A `200` means the resulting controller state was read back: `stat.dout` after an output, `stat.g5x_offset` after G10 L2, the tool table after G10 L1, interpreter idle after MDI, task state after e-stop, `stat.din` after an input.
- Timeouts: endpoints that wait accept an optional `timeout_s` (0–3600]. Defaults are in `config/gateway.yaml`.
- Units: mm, seconds. Machine coordinates = joint positions (trivkins). Z travel is 0 (home, up) to −200.
- Commands are serialised by one lock. World-side simulation inputs (`/io/inputs`, `/sim/*`) use a separate path, so they work while an MDI command waits in M66.
- All events go to `run/logs/gateway.jsonl` (structured JSON lines).

## Endpoints

| Method | Path | Body | Purpose |
|---|---|---|---|
| GET | `/health` | – | `{api_version, controller_connected}` |
| GET | `/status` | – | Fresh full snapshot (see below). Not cached. |
| GET | `/io/map` | – | The I/O map (`config/io_map.yaml`) incl. `status_outputs`, `status_analog`, `fault_codes`. ROS uses this, so pin numbers are never duplicated. |
| GET | `/io` | – | `{outputs: {name: 0/1}, inputs: {name: 0/1}}` |
| GET | `/offsets` | – | Active work offset, G92, TLO, tool table |
| GET | `/messages?since=<seq>` | – | LinuxCNC error-channel messages after `seq` |
| GET | `/program/run[?run_id=]` | – | Current/last run record, or a specific run (last 50 kept) |
| POST | `/machine/enable` | – | E-stop reset → ON → home all. Each step confirmed. Refused while the external e-stop is pressed. |
| POST | `/machine/estop` | – | Software e-stop → task state ESTOP (confirmed). An active run becomes `ESTOPPED`. |
| POST | `/mdi` | `{command, timeout_s?}` | One MDI line. Returns errors and DEBUG/MSG text. Refused while busy. |
| POST | `/program/upload` | `{name, content}` | Writes `programs/jobs/<name>.ngc` (≤ 256 KiB) |
| POST | `/program/validate` | `{program, require_end_marker?}` | **LinuxCNC interpreter** dry run (rs274), see below |
| POST | `/program/run` | `{program, timeout_s?}` | Starts AUTO run and returns at once with a run record (`state: RUNNING`). Poll `/program/run`. |
| POST | `/program/pause` / `/program/resume` | – | Feed hold / resume, confirmed from `stat.paused` |
| POST | `/program/abort` | `{reason?}` | Abort, confirmed interpreter idle. The run becomes `ABORTED`. |
| POST | `/offsets/work` | `{x_mm, y_mm, z_mm}` | `G10 L2 P1` (G54) + `G54`, confirmed from `stat.g5x_offset`. Sanity bound ±200 mm. |
| POST | `/offsets/tool` | `{tool, radius_mm?, length_mm?}` | `G10 L1`, confirmed from the tool table |
| POST | `/io/output` | `{name, value}` | `M64`/`M65` via MDI, confirmed from `stat.dout` |
| POST | `/io/inputs` | `{inputs: {name: 0/1}}` | **Simulation:** world sensors → `motion.digital-in-NN` (via HAL signals) |
| POST | `/sim/estop` | `{pressed: bool}` | **Simulation:** external e-stop button in the HAL enable chain |
| POST | `/sim/probe_surface` | `{z_machine_mm \| null}` | **Simulation:** true stock-top Z for the HAL probe comparator |

`program` is a path relative to `programs/` (e.g. `demo_rect_40x30.ngc`, `jobs/J42.ngc`). Absolute paths and `..` are rejected.

## Program run records
```json
{"run_id": "1d0880a4e403", "program": "demo_rect_40x30.ngc", "state": "COMPLETED",
 "started": 1796122100.1, "ended": 1796122131.4, "duration_s": 31.3, "timeout_s": 120,
 "paused_s": 0.0, "errors": [], "fault_code": null, "reason": null,
 "abort_requested": false, "end_marker_seen": true, "seen_active": true,
 "messages": [{"seq": 41, "kind": "operator_display", "is_error": false, "text": "CNC_PROGRAM_END"}],
 "final_position_machine_mm": [-35.0, -30.0, 0.0], "final_task_state": "ON", "final_line": 30}
```

| `state` | Meaning |
|---|---|
| `RUNNING` | Interpreter active |
| `COMPLETED` | Idle, no errors, **and** the completion marker `CNC_PROGRAM_END` was seen |
| `FAILED` | An error-channel message arrived during the run. `fault_code` is set if the text contains `CNC_FAULT <code>` (from `(abort, CNC_FAULT …)` in G-code), e.g. `door_open_timeout`, `chuck_clamp_timeout`. |
| `ABORTED` | Abort requested, or the program stopped without reaching the marker (external abort) |
| `TIMEOUT` | Active run time (pauses excluded) exceeded `timeout_s`; the gateway aborted it |
| `ESTOPPED` | Machine left the ON state during the run |
| `DISCONNECTED` | LinuxCNC went away during the run |

**Outcome from status outputs, not messages.** LinuxCNC's message channel is a single-consumer queue, and a GUI such as AXIS reads it too. The outcome therefore comes from controller outputs any client can read:
- `status_outputs.program_end` (digital): set by `o<cnc_end>` after the motion queue drained.
- `status_analog.fault_code` (analog): set by the handshake subroutines before `(abort, …)`; codes are in `io_map.yaml` `fault_codes`.
- `status_analog.probe_z` (analog): `o<probe_top>` writes the contact Z.

The gateway resets all three before every run (confirmed by read-back). Run records then carry `completion_source` (`status_output` or `message`), `status_fault_code` and `probe_z_work_mm`. Messages are still drained at 100 Hz, as human-readable detail. Mode changes and MDI use bounded retries, because a GUI can switch modes.

**Program start with a second client.** AXIS switches LinuxCNC to MANUAL when it notices the interpreter went idle in AUTO, and it can notice late: after the gateway's mode change, before `AUTO_RUN` executes. LinuxCNC then refuses the run. The gateway retries the start (up to 4 times, `mode_contention` in the log) only when the program provably never started (interpreter idle, mode lost, no completion marker or fault code). While the start is being confirmed, a run that never became active ends only with evidence (completion marker, fault code, abort); a real non-start is reported as FAILED "program did not start" and aborted. LinuxCNC 2.9 refuses `AUTO_RUN` outside AUTO mode without any error message, so the gateway detects it from the mode and interpreter state.

**Why a completion marker?** "Interpreter went idle with no error" is also what an abort looks like. Every gateway-run program ends with `o<cnc_end> call`. That subroutine executes `M66 P0 L0`, a queue buster that waits until all queued motion has finished, and then emits `(DEBUG, CNC_PROGRAM_END)`. Verified: the marker appears when the last move has completed (X = 30.000 at 3.08 s), and never after an abort.

## `/status` snapshot (abridged)
```json
{"connected": true, "processes": {"milltask": 73260, "io": 73234, "linuxcncsvr": 73230},
 "machine": {"task_state": "ON", "estop": false, "all_homed": true, "task_mode": "MDI",
             "interp_state": "IDLE", "exec_state": "DONE", "paused": false, "ext_estop_pressed": false},
 "program": {"file": "...", "current_line": 0, "motion_line": 0, "run_id": "...", "run_state": "COMPLETED"},
 "position": {"machine_mm": [0,0,0], "joints_mm": [0,0,0], "work_mm": [20,15,160], "current_velocity_mm_s": 0},
 "offsets": {"g5x_index": 1, "g5x_name": "G54", "g5x_mm": [-20,-15,-160], "g92_mm": [0,0,0],
             "rotation_xy_deg": 0, "tool_length_offset_mm": [0,0,0]},
 "tool": {"in_spindle": 0, "table": [{"tool": 1, "diameter_mm": 6.0, "length_mm": 50.0}, ...]},
 "io": {"outputs": {"door_open_req": 0, ...}, "inputs": {"door_is_closed": 1, ...}},
 "probe": {"tripped": false, "probing": false, "input": 0, "probed_position_mm": [...],
           "sim_surface_z_machine_mm": null}}
```
- `joints_mm` is `stat.joint_actual_position`, the controller's feedback. ROS joint states come from this.
- `work_mm = machine − G5x − G92 − TLO` (only when XY rotation is 0, otherwise `null`). Verified against LinuxCNC's own `#5420–#5422`.
- When disconnected: `{"connected": false, "reason": "..."}`.

## Validation (`/program/validate`)
- Runs **`rs274`**, LinuxCNC's own rs274ngc interpreter in standalone mode, with our INI and tool table. It's seeded with the **live** G54/G92 offsets, because LinuxCNC only writes the `.var` file at shutdown.
- `rs274` runs with `HOME` set to a temp dir. Otherwise it rewrites the live controller's `~/.tool.mmap`.
- Canonical output is post-processed (not the G-code) to give joint-space extents (`canon + G5x + G92 + TLO`), checked against the INI soft limits, plus tools used and messages.
- `valid` is false on: interpreter error, soft-limit violation, non-metric units, or completion marker not reached.

**Known limitations, and why it's still useful.** Probe moves end at their programmed end point (no contact model). M66 inputs aren't live, so the program takes the no-timeout branch. Arc extents use the full circle's bounding box (conservative). Only G54 with zero rotation is supported. The **run-time** checks (soft limits, probe, M66) are LinuxCNC's own, as integration tests 04, 10 and 12 show.

## Simulation-only endpoints (labelled honestly)
`/io/inputs`, `/sim/estop` and `/sim/probe_surface` stand in for physical sensors and wiring. In Phase 1 the integration tests drive them. From Phase 3, Gazebo-side ROS nodes will. They change HAL signals that LinuxCNC reads. They never change controller state directly.

## Controller liveness
NML shared memory outlives a crashed `milltask`, so `stat.poll()` keeps returning frozen data. Each monitor cycle, the gateway checks that `milltask`, `io` and `linuxcncsvr` are alive: PIDs are matched by name **and** our INI path, because the PID namespace is shared with the host. When a LinuxCNC session ends, the gateway re-executes itself with the same PID, so the next session gets fresh shared-memory mappings.
