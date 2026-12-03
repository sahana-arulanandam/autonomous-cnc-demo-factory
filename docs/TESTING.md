# Testing

Tests are named by the tier of reality they exercise. **Mocks are allowed only in the unit tiers and are labelled as mocks**; a test that mocks LinuxCNC is never called an integration test. Integration tiers replace the *world* (the test answers the door sensor), never the controller.

| Tier | Location | What is real | Count |
|---|---|---|---|
| Controller unit | `linuxcnc/tests/unit/` | I/O map and validation logic (no LinuxCNC) | 12 |
| Controller integration | `linuxcnc/tests/integration/test_gateway_linuxcnc.py` | LinuxCNC + gateway over HTTP; the test plays the world | 24 |
| Restart regression | `linuxcnc/tests/integration/test_restart_regression.sh` | LinuxCNC restarted under a running gateway | 1 |
| ROS unit | `ros2/tests/unit/` | pure logic (feedback decision, cell math), source rules (architecture boundary, logging pattern), bridge vs a **labelled mock** gateway | 27 |
| ROS bridge integration | `ros2/tests/integration/test_bridge_ros.py` | ROS ↔ bridge ↔ gateway ↔ LinuxCNC; the test plays the world | 11 |
| Simulation | `ros2/tests/integration/test_sim_cell.py` | + Gazebo and the world nodes | 4 |
| End-to-end | `ros2/tests/e2e/test_e2e_cell.py` | the whole cell through the job manager, 14 scenarios | 14 |

## Commands and preconditions
The controller tests use `unittest` (the LinuxCNC image has no pytest); the ROS tests use pytest.

```bash
# Controller side (LinuxCNC container)
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/run_tests.sh unit         # no LinuxCNC needed
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/run_tests.sh integration  # controller running, ROS world stopped
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/run_tests.sh restart      # restarts LinuxCNC
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/run_tests.sh all          # unit + integration + restart

# ROS side (ROS container)
docker compose exec ros2 bash
source /root/cnc_demo/scripts/env.sh
/root/cnc_demo/scripts/run_tests.sh unit                                   # nothing else needed
/root/cnc_demo/scripts/svc.sh start bridge && /root/cnc_demo/scripts/run_tests.sh bridge
/root/cnc_demo/scripts/svc.sh start sim    && /root/cnc_demo/scripts/run_tests.sh sim
/root/cnc_demo/scripts/svc.sh start all    && /root/cnc_demo/scripts/run_tests.sh e2e      # ≈40 min, cell must be IDLE
/root/cnc_demo/scripts/svc.sh stop all
```

**Exclusive world:** the controller integration and bridge tiers play the world themselves. If the Gazebo world nodes (`sim`) are running at the same time, two "worlds" answer the door and the results are meaningless. Stop the ROS world (`svc.sh stop all`, or stop the launch) first. The controller tests set the default G54 and tool table themselves, because a previous cell run legitimately changes them.

## Results recorded for this release
| Tier | Result | Date |
|---|---|---|
| Controller unit / integration / restart | 12/12, 24/24, PASS | 2026-12-03 |
| ROS unit | 27/27 | 2026-12-03 |
| ROS bridge integration | 11/11 | 2026-12-03 |
| Simulation | 4/4 | 2026-12-03 |
| End-to-end (one clean run, ≈40 min) | 14/14 | 2026-12-02 |

The same tiers (except end-to-end) were also run in freshly built images from `docker compose build`, with identical results, plus one nominal job through the full cell ([INSTALLATION.md](INSTALLATION.md#verification-of-this-setup)).

The end-to-end tier (≈40 min) was not re-run after the final small changes of 2026-12-03: the fault code is now written before a handshake abort (covered by the controller tier), safe stops are counted in the job metrics, and the CLI handles closed pipes.

## End-to-end scenarios
`test_01_nominal_job_completes_and_part_accepted`, `test_02_invalid_program_is_rejected_by_linuxcnc_validation`, `test_03_door_jam_recovered_by_bounded_retry`, `test_04_door_jam_escalates_after_retries`, `test_05_navigation_failure_recovered_by_retry`, `test_06_navigation_failure_stops_job_after_limit`, `test_07_program_abort_blocks_collection_and_needs_reapproval`, `test_08_estop_enters_safe_stop_and_requires_reset_and_reapproval`, `test_09_probe_failure_stops_machining_without_offset`, `test_10_invalid_measurement_never_corrects`, `test_11_out_of_tolerance_part_rejected_and_radius_corrected`, `test_12_next_part_accepted_after_correction`, `test_13_large_deviation_safe_stop_without_correction`, `test_14_repeated_deviation_escalates`.

## Batch evaluation
```bash
ros2 run cell_tools batch                                       # default mix: 15 jobs covering all faults (≈45 min)
ros2 run cell_tools batch --mix nominal,door_jam_1 --repeat 3
```
Human-only steps (approval, re-approval, clearing, e-stop release and reset, tool replacement) are performed by a **labelled simulated operator** and counted as escalations. Reports: `ros2/reports/batch_<time>.{json,md}`. Example: [reports/batch_20261202_012037.md](reports/batch_20261202_012037.md).

## Observability while testing
- `ros2/logs/jobs/<job_id>/events.jsonl`: per-job structured events (`kind`: state, info, fault, recovery, human).
- `linuxcnc/run/logs/gateway.jsonl`: every controller command, result and read-back.
- `linuxcnc/run/logs/milltask_exit.log`: exit status and signal of LinuxCNC's task process.
- `/diagnostics` (`ros2 run rqt_robot_monitor rqt_robot_monitor`), `/cell/state`, rosbag2 (`record:=true`).
