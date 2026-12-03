# Installation

## 1. Host requirements
- Linux x86-64 with Docker Engine and the Compose plugin (`docker compose version`).
- 8 GB RAM was sufficient in testing (headless ROS side ≈ 0.9 GB, controller ≈ 60 MB, GUIs ≈ 0.65 GB more); 4+ CPU cores recommended.
- Free host ports: 5200 (gateway), 8000 (job manager), 5005 (LinuxCNC's NML server). Both containers use host networking.
- Optional GUIs: an X11 display (`DISPLAY`) and `xhost +local:`; Gazebo's GUI needs GPU access.

## 2. Build the images
```bash
git clone https://github.com/sahana-arulanandam/autonomous-cnc-demo-factory.git
cd autonomous-cnc-demo-factory
cp .env.example .env            # optional: CNC_UID/CNC_GID = $(id -u)/$(id -g), DISPLAY
docker compose build
```
- `docker/linuxcnc/Dockerfile`: `debian:trixie` + `linuxcnc-uspace` (2.9.4 from Debian main), Python 3 + PyYAML, user `cnc` with the UID/GID from `.env`.
- `docker/ros2/Dockerfile`: `ros:jazzy-ros-base` + Nav2, `ros_gz` (Gazebo Harmonic), RViz2, `topic_tools`, diagnostics, rosbag2 MCAP, colcon, pytest.

Why two images: LinuxCNC 2.9 packages target Debian 13 (Python 3.13); ROS 2 Jazzy targets Ubuntu 24.04 (Python 3.12).

## 3. Start the containers
```bash
docker compose up -d            # containers idle (sleep) until you start the cell
docker compose ps
```
The repository's `linuxcnc/` is mounted at `/home/cnc/cnc_demo` and `ros2/` at `/root/cnc_demo`. All scripts and configuration use these in-container paths.

The LinuxCNC container runs `privileged` (LinuxCNC's uspace real-time threads). For GUIs, set `DISPLAY` in `.env` before `up`.

## 4. One-time ROS setup
```bash
docker compose exec ros2 /root/cnc_demo/scripts/setup.sh
```
This creates `ros2/job_manager/.venv` (FastAPI, uvicorn, pydantic from `job_manager/requirements.txt`) and runs `colcon build` (`scripts/build.sh`, low parallelism for small machines). It is idempotent; rerun `scripts/build.sh` after code changes.

## 5. Start the controller
```bash
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/start_controller.sh          # headless
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/start_controller.sh --gui    # with AXIS (needs DISPLAY)
docker compose exec linuxcnc curl -s http://127.0.0.1:5200/health
```
LinuxCNC starts from `linuxcnc/config/cnc_demo.ini`; the default tool table and parameter file are copied into `linuxcnc/run/` on each start (`--keep-state` keeps them). LinuxCNC's own logs, when started without a tty, go to `/tmp/linuxcnc.{print,debug}.*` in the container; the gateway logs to `linuxcnc/run/logs/gateway.jsonl`.

## 6. Start the ROS side
```bash
docker compose exec ros2 bash
source /root/cnc_demo/scripts/env.sh                     # ROS_DOMAIN_ID=42, localhost discovery, overlay
ros2 launch factory_bringup cell.launch.py               # Gazebo GUI + RViz2 + everything
ros2 launch factory_bringup cell.launch.py gui:=false rviz:=false     # headless
ros2 launch factory_bringup cell.launch.py record:=true  # + rosbag2 MCAP into ros2/bags/
```
The launch starts the job manager, `cnc_bridge`, Gazebo (server, optional GUI client), `ros_gz_bridge`, the world nodes, Nav2 and `amr_server`, perception, inspection, feedback, the orchestrator, the RViz markers and menu, and RViz2.

For tests and debugging, `scripts/svc.sh start|stop|status <job_manager|bridge|sim|nav|cell|all|full>` runs parts of the ROS side in the background (logs in `ros2/logs/<service>.log`).

## 7. First job
```bash
ros2 run cell_tools cellctl start                         # a fresh LinuxCNC is in e-stop: release + reset safe stop
ros2 run cell_tools cellctl submit --approve --follow     # ≈3 min → COMPLETED, ACCEPTED
```

## 8. Shut down
```bash
# Ctrl-C the ROS launch (or: /root/cnc_demo/scripts/svc.sh stop all)
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/stop_controller.sh
docker compose down
```

## Troubleshooting
| Symptom | Cause / fix |
|---|---|
| `start_linuxcnc.sh`: lock file exists | another LinuxCNC instance is running in the container; a stale lock without LinuxCNC processes is removed automatically |
| every controller command times out after a container restart; LinuxCNC log shows `timed out waiting for last command done` | LinuxCNC was killed without cleanup and its shared memory survived (host IPC namespace). `start_linuxcnc.sh` removes stale LinuxCNC shared memory automatically when no LinuxCNC process exists; restart the controller (`stop_controller.sh && start_controller.sh`) |
| LinuxCNC stopped and `/health` shows `controller_connected: false` | closing the AXIS window shuts LinuxCNC down; the gateway keeps running. Restart with `start_controller.sh --gui` |
| gateway fails to bind | port 5200 in use on the host |
| cell in SAFE_STOP right after start | LinuxCNC starts in e-stop: `cellctl start` |
| `cellctl` shows "no orchestrator" | the ROS launch is not running, or `env.sh` was not sourced (different domain) |
| job stays SUBMITTED | orchestrator busy (one job at a time), or gateway down (`curl :5200/health`) |
| Gazebo GUI black or slow | no GPU access in the container; use `gui:=false` and RViz2 |
| `could not hold mode MDI` | another LinuxCNC client (e.g. AXIS buttons) switches modes during a job |
| files in `ros2/` owned by root | created by the ROS container; `sudo chown -R $(id -u):$(id -g) ros2` on the host if needed |

## Verification of this setup
On 2026-12-03 both images were built from these Dockerfiles with no prior cache (LinuxCNC image ≈2.1 GB, ROS image ≈4.1 GB). In the fresh containers, `setup.sh` created the venv and built all 10 packages, and these all passed: controller unit 12/12, integration 24/24 and restart regression; ROS unit 27/27, bridge 11/11, simulation 4/4; one nominal job through the full cell (COMPLETED, ACCEPTED). Verification was done on the development laptop (Linux x86-64), not on a second machine.
