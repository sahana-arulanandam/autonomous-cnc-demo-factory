# Limitations

## Implemented for real (same code paths as with hardware)
G-code interpretation, validation and motion planning in LinuxCNC; offsets, cutter and length compensation, `G38.2` probing, `M64/M65/M66/M68` I/O; the handshake protocol; the gateway; the ROS 2 interfaces; Nav2 planning and control; orchestration, approval, retries, escalation; the feedback decision logic.

## Physically simulated (Gazebo)
AMR motion (differential drive, contact, inertia, 10 ms steps), door, chuck jaw and loader joints, the barrier used to block routes.

## Kinematic or modelled
| Item | Model |
|---|---|
| CNC axes in Gazebo | follow LinuxCNC joint feedback; LinuxCNC drives loop-back "motors" in HAL (no servo dynamics, no cutting forces) |
| Part transport | attached/detached kinematically at stations |
| Camera | true placement + Gaussian noise (σ 0.05 mm) + validity flag; no images |
| Touch probe | HAL comparator against the true stock height; no pre-travel, noise or stylus deflection |
| Material removal | 2-D model from the executed tool path and the true tool radius; valid for outside-profile boss programs |
| Inspection gauge | true geometry + Gaussian noise (σ 3 µm) + optional bias |
| Tool wear | a configurable radius loss per job |
| Localization | ground-truth odometry (`map` = `odom`); no lidar or AMCL |

## Mocked (tests only)
`ros2/tests/unit/test_bridge_unit_mock.py` uses a labelled fake gateway. Integration tests replace the world, never LinuxCNC. Batch runs and end-to-end tests use a labelled simulated operator.

## Not implemented
- Safety-rated e-stop / guarding: the HAL e-stop chain is functional only.
- Real-time kernel: the containers run LinuxCNC uspace on whatever kernel the host has.
- Spindle, coolant, chip handling; tool changer; tool-life management (one cutter + probe).
- Rotated work offsets (a rotation > 0.5° is refused, not compensated).
- Resume from the middle of a program (after abort or e-stop the program reruns from the start).
- Obstacle perception on the AMR; multiple robots; scheduling and buffers.
- Authentication or TLS on the gateway and job manager (both bind to localhost); a database for jobs.

## Known issues
- With the AXIS GUI open, AXIS and the gateway compete for LinuxCNC's single-consumer message channel and task mode (AXIS switches to MANUAL when it sees a program go idle). Run outcomes are protected (status outputs; bounded mode retries for MDI and program start, logged as `mode_contention`), but error texts may be missing from run records.
- The multi-node Python world process uses about one CPU core (rclpy executor overhead).
- Door retries are blind (no cause check). Fault injection triggers at configured moments, which suits repeatable tests but is not a reliability study.
- The 58 % inspection pass rate in the example batch reflects the fault-heavy scenario mix.

## What would change for hardware
| Layer | Change |
|---|---|
| Controller | real drives (Mesa or EtherCAT) on PREEMPT_RT; hard-wired safety chain; real sensors on the same `motion.digital-in` pins (`io_map.yaml` unchanged); calibrated touch probe |
| Gateway | authentication, TLS, binding to the cell network; firewall LinuxCNC's NML port 5005 |
| AMR | lidar, AMCL/SLAM, collision monitor, docking with dock detection, physical loader with grasp verification |
| Quality | real metrology into the same report schema; SPC; tool-life management |
| Operations | database, MES integration, user roles for approval |
