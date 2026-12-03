# Autonomous CNC Demo: ROS 2 side

Runs in the ROS 2 Jazzy container, where this directory is mounted at `/root/cnc_demo`.

```
ros2_ws/src/   cnc_interfaces, cell_interfaces, cnc_bridge, cell_sim, amr_navigation, workpiece_perception,
               inspection_system, factory_orchestrator, factory_bringup, cell_tools
job_manager/   FastAPI job store and approval gate (app.py, templates/, requirements.txt)
scripts/       setup.sh (venv + build), build.sh, env.sh (source me), svc.sh, run_tests.sh, start|stop_bridge.sh
tests/         unit/ (incl. labelled mock gateway), integration/ (bridge, simulation), e2e/, fixtures/
```
Runtime output (ignored): `ros2_ws/{build,install,log}`, `logs/`, `reports/`, `run/`, `bags/`, `job_manager/{.venv,data}`.

```bash
docker compose exec ros2 /root/cnc_demo/scripts/setup.sh
docker compose exec ros2 bash
source /root/cnc_demo/scripts/env.sh
ros2 launch factory_bringup cell.launch.py
```
Interfaces: [../docs/ROS_INTERFACES.md](../docs/ROS_INTERFACES.md).
