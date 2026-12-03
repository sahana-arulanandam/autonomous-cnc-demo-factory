# ROS 2 Interfaces (Phases 2–6)

Code: `ros2/ros2_ws/src/{cnc_interfaces,cnc_bridge,cell_interfaces,…}` (mounted at `/root/cnc_demo` in the ROS container).
- Domain `ROS_DOMAIN_ID=42`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (`scripts/env.sh`).
- All values are SI (m, s). mm appear only at the gateway boundary, in `cnc_bridge/convert.py`.
- Gateway behind it: `docs/GATEWAY_API.md`.

| Kind | Name | Type | Notes |
|---|---|---|---|
| topic | `/cnc/status` | `cnc_interfaces/ControllerStatus` | 20 Hz. `gateway_reachable`, `connected`, `reason`; task/interp/exec state; machine and work position; G54/G92/TLO; probe |
| topic | `/cnc/joint_states` | `sensor_msgs/JointState` | 20 Hz. **LinuxCNC joint feedback** ÷ 1000 (D-025). Not published while disconnected |
| topic | `/cnc/io_state` | `cnc_interfaces/IoState` | 20 Hz. Names from `io_map.yaml` via the gateway |
| topic | `/cnc/program_state` | `cnc_interfaces/ProgramState` | Run record: state, `fault_code`, errors, `end_marker_seen`. 5 Hz while running, 2 Hz idle |
| topic | `/diagnostics` | `diagnostic_msgs/DiagnosticArray` | `cnc_bridge: gateway`, `cnc_bridge: controller` (D-027) |
| action | `/cnc/run_program` | `cnc_interfaces/RunProgram` | Goal: `program`, `timeout_s`. Feedback 5 Hz. Result: `state` COMPLETED / FAILED / ABORTED / TIMEOUT / ESTOPPED / DISCONNECTED / REJECTED / BRIDGE_ERROR. One goal at a time. Cancel = controller abort |
| service | `/cnc/set_output` | `cnc_interfaces/SetDigitalOutput` | M64/M65, confirmed by `stat.dout` |
| service | `/cnc/set_work_offset` | `cnc_interfaces/SetWorkOffset` | G10 L2 P1, returns the offset read back |
| service | `/cnc/enable` / `/cnc/estop` | `std_srvs/Trigger` | Reset + ON + home / software e-stop (confirmed) |
| service | `/cnc/sim/set_inputs` | `cnc_interfaces/SetSimInputs` | **Simulation only:** world sensors → LinuxCNC inputs (D-026) |
| service | `/cnc/set_tool_offset` | `cnc_interfaces/SetToolOffset` | G10 L1, returns radius/length read back |
| service | `/cnc/validate_program` | `cnc_interfaces/ValidateProgram` | Upload to `jobs/` + LinuxCNC rs274 validation |
| service | `/cnc/abort` | `std_srvs/Trigger` | Abort, confirmed |
| service | `/cnc/sim/set_probe_surface`, `/cnc/sim/set_ext_estop` | `SetProbeSurface`, `std_srvs/SetBool` | **Simulation only:** true stock top; external e-stop button |

`ControllerStatus` also carries the live tool table (`tool_ids`, `tool_radius_m`, `tool_length_m`). `RunProgram.Result.messages` carries operator messages (e.g. `CNC_PROBE_Z=-0.138`).

## Cell capabilities (`cell_interfaces`)
| Kind | Name | Type | Server |
|---|---|---|---|
| action | `/amr/navigate_to_station` | `NavigateToStation` | `amr_server` (Nav2 NavigateToPose to staging; timeout; codes) |
| action | `/amr/dock`, `/amr/undock` | `Dock`, `Undock` | `amr_server` (odometry approach + pose verification) |
| action | `/amr/transfer_part` | `TransferPart` | `amr_server` (loader; interlocks: docked, door open + chuck released) |
| topic | `/amr/state` | `AmrState` | `amr_server` |
| topic | `/perception/workpiece_pose` | `WorkpiecePose` | `camera_model` (sensor model, frame `fixture_nominal`) |
| service | `/perception/apply_work_offset` | `ApplyWorkOffset` | `offset_node` (camera X/Y, probe Z; validated, via `/cnc/set_work_offset`) |
| action | `/inspection/inspect` | `Inspect` | `inspection_station` (simulated gauge; JSON report) |
| service | `/inspection/evaluate_feedback` | `EvaluateFeedback` | `feedback_controller` (bounded T1 radius correction, D-030) |
| service | `/inspection/reset_feedback`, `/inspection/tool_replaced` | `std_srvs/Trigger` | `feedback_controller` |
| topic | `/cell/state` | `std_msgs/String` (JSON) | `factory_orchestrator` |
| topic | `/sim/fault_plan` (latched) | `std_msgs/String` (JSON) | `factory_orchestrator` → world nodes (**simulation only**) |
| topic / services | `/sim/parts`, `/sim/move_part`, `/sim/get_part_truth`, `/sim/operator_clear`, `/sim/replace_tool`, `/sim/sync_world` | | `part_world` (**simulation only**) |

TF: `map → odom → base_link` (odometry), `map → cnc_machine → fixture_nominal` (static, camera_model).

Service responses carry `success`, `code` (gateway error code, or `unreachable`) and `message`.

## Coordinates
| Quantity | LinuxCNC | ROS |
|---|---|---|
| Joint/machine position | mm, home 0, Z− down | m, same sign and zero |
| Work position | mm, `machine − G5x − G92 − TLO` | m (`position_work_m`, valid only when no XY rotation) |
| Work offset | G54 mm | `work_offset_m` |
Gazebo (Phase 3) must use the same joint convention. Any difference will be documented here.

## Run / test
```
docker compose exec ros2 /root/cnc_demo/scripts/build.sh
docker compose exec ros2 /root/cnc_demo/scripts/start_bridge.sh        # stop_bridge.sh
docker compose exec ros2 /root/cnc_demo/scripts/run_tests.sh unit      # see docs/TESTING.md for the other tiers
```
