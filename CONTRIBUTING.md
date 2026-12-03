# Contributing

Issues and pull requests are welcome.

## Ground rules (architecture)
- LinuxCNC is the only G-code interpreter and motion source. Do not add G-code parsing or axis trajectories on the ROS side.
- Only `linuxcnc/gateway/` may import `linuxcnc` or `hal` (enforced by `ros2/tests/unit/test_source_rules.py`).
- Gateway code is Python stdlib + PyYAML only. Mutating endpoints must confirm the resulting controller state before reporting success.
- Orchestration (sequencing, retries, escalation) lives only in `factory_orchestrator`.
- I/O pin numbers live only in `linuxcnc/config/io_map.yaml`.
- SI units in ROS; millimetres only at the LinuxCNC boundary (converted in `cnc_bridge/convert.py`).
- Timeouts, poses, limits and pins come from YAML configuration, not literals in code.
- rclpy pins one severity per logging call site: never write `(log.info if ok else log.error)(...)` (also enforced by a source-rule test).

## Workflow
1. Set up the containers ([docs/INSTALLATION.md](docs/INSTALLATION.md)).
2. Make the change; rebuild with `/root/cnc_demo/scripts/build.sh` (ROS side) or restart the controller (`stop_controller.sh && start_controller.sh`).
3. Run the tests of the tiers you touched ([docs/TESTING.md](docs/TESTING.md)). Mocks belong only in `tests/unit/` and must be labelled as mocks.
4. Describe in the pull request what is controller-executed, simulated or modelled if your change touches that boundary.

Code comments refer to entries such as `J-015` and `D-030`. `D-xxx` are design decisions in [docs/DECISIONS.md](docs/DECISIONS.md); `J-xxx` refer to the authors' internal development log, which is not part of this repository.
