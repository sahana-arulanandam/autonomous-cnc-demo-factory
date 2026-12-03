# Fault handling

## Principles
1. **Detect at the source.** The component closest to the physics decides: LinuxCNC decides that the door did not open (`M66` timeout), that the probe missed (`G38.2` error), that the machine is in e-stop; Nav2 decides that the robot is not progressing.
2. **Name it.** Every failure carries a code (`door_open_timeout`, `NAV_FAILED`, `PROBE_FAILED`, …) and a reason, end to end.
3. **Retry only what is safe, a bounded number of times.** Door jams and navigation failures: 3 attempts (`ros2/ros2_ws/src/factory_orchestrator/config/orchestrator.yaml`). Nothing else is retried automatically.
4. **Escalate loudly.** When the cell cannot continue it makes itself safe (abort the program, withdraw the door request and cycle output), says what a person must do (`needs_operator` in `/cell/state`), and waits.
5. **Log once, structured.** Fault, recovery and human events are JSON lines in the job's `events.jsonl`.

## FAULT vs SAFE_STOP
| | FAULT | SAFE_STOP |
|---|---|---|
| Meaning | the job cannot continue; the cell is in a known state | something unsafe or untrustworthy happened |
| Causes | probe miss, 3 door jams, 3 navigation failures, external abort, invalid camera estimate, any unexpected error | e-stop; large measurement deviation; 2 rejected parts or 2 invalid measurements in a row |
| Way out | `needs: operator_clear` → `cellctl op clear_cell` (part to scrap, AMR home, IDLE); `needs: reapproval` → `cellctl approve` (machining reruns) | `cellctl op reset_safe_stop`: refused while the external e-stop is pressed; re-enables and homes LinuxCNC (confirmed); resets the feedback counters. If it happened during machining, the job then needs re-approval |

## Fault injection
Faults are set per job in `sim_faults` and published on the latched topic `/sim/fault_plan`; only the simulated world reacts to them. Presets (`ros2 run cell_tools cellctl presets`):

| Preset | `sim_faults` | Detected by | Cell reaction |
|---|---|---|---|
| `door_jam_1` / `door_jam_3` | `{"door_jam": N}` | LinuxCNC `M66` timeout in `o<door_open>` → `FAILED`, fault code 1 | withdraw request, retry (max 3) / FAULT `DOOR_JAM` |
| `nav_block_1` / `nav_block_persistent` | `{"nav_block": {"station": "cnc", "count": N}}` | Nav2 progress checker → `NAV_FAILED` | retry after 2 s (max 3) / FAULT `NAVIGATION_FAILED` |
| `program_abort` | `{"program_abort_at_s": 3.0}` | gateway: run `ABORTED` | FAULT `PROGRAM_ABORTED`, part not collected, re-approval |
| `estop` | `{"estop_at_s": 3.0}` | LinuxCNC task state ESTOP (HAL e-stop chain) | SAFE_STOP |
| `probe_miss` | `{"probe_miss": true}` | LinuxCNC `G38.2` error | FAULT `PROBE_FAILED`, G54 untouched |
| `camera_invalid` | `{"camera_invalid": true}` | offset node: `INVALID_MEASUREMENT` | FAULT `LOCALIZATION_FAILED`, G54 untouched |
| `tool_wear` | `{"tool_wear_add_mm": 0.04}` | gauge + feedback decision | reject + bounded radius correction; 2 in a row → SAFE_STOP |
| `measurement_bias` | `{"measurement_bias_mm": 0.5}` | feedback: deviation > 0.25 mm | SAFE_STOP, no correction |
| `measurement_invalid` | `{"measurement_invalid": true}` | gauge validity flag | reject (quarantine), no correction; 2 in a row → SAFE_STOP |

Also accepted: `placement_mm` (part seated off-nominal by `[dx, dy, dz]` mm instead of a random placement). Custom combinations: `cellctl submit --faults '{"door_jam": 2, "tool_wear_add_mm": 0.03}'`.

## Feedback correction rules (`inspection_system/config/inspection.yaml`)
- Invalid measurement: no correction.
- Any deviation > 0.25 mm: SAFE_STOP, no correction.
- Width and length deviations must agree within 0.03 mm (a cutter-radius error moves both equally); their mean δ above the 0.02 mm deadband → ΔR = clamp(−δ/2, ±0.03 mm) on tool 1.
- Cumulative |R − 3.000| > 0.15 mm → no correction, escalate (replace the tool).

## Infrastructure faults
| Fault | Detection | Reaction |
|---|---|---|
| LinuxCNC process dies | gateway checks the milltask/io/linuxcncsvr PIDs every monitor cycle (≈0.5 s measured) | health false, commands 503, running program `DISCONNECTED` |
| LinuxCNC restarted | session change | gateway re-execs itself (drops stale shared-memory mappings) |
| gateway unreachable | bridge: 3 consecutive failed polls | `gateway_reachable: false`, diagnostics ERROR, running goal ends `BRIDGE_ERROR` |
| action/service never answers | orchestrator per-call timeouts | `ACTION_TIMEOUT` / `SERVICE_TIMEOUT` fault |
| node callback exception | guarded executors in multi-node processes | logged with traceback, process continues |
| orchestrator bug | top-level handler | `INTERNAL_ERROR` fault, make safe |

## Making safe is best effort
If the controller is unreachable, software cannot make it safe. That is why a real cell needs a hard-wired safety circuit ([LIMITATIONS.md](LIMITATIONS.md)).
