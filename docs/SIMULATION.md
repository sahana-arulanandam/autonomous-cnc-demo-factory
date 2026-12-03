# What Is Real, What Is Simulated

| Part of the cell | How it is produced | Category |
|---|---|---|
| G-code interpretation, motion planning, axis positions | LinuxCNC 2.9.4 (milltask + motmod, servo thread 1 ms). Motors are perfect loop-backs. | **Controller-executed** |
| Door / chuck handshake logic (M64, M65, M66 + timeout) | LinuxCNC executing our subroutines | **Controller-executed** |
| G38.2 probing (contact detection, failure on no contact) | LinuxCNC + HAL comparator in the servo thread; surface height from the simulated world (D-006, D-034) | **Controller-executed**, simulated sensor |
| Program validation | LinuxCNC's own `rs274` interpreter (D-018) | **Controller-executed** |
| G54, tool radius changes | LinuxCNC (G10 L2 / G10 L1), read back | **Controller-executed** |
| AMR motion, collisions (e.g. the navigation-fault barrier) | Gazebo physics (DART), differential drive | **Physically simulated** |
| AMR localization | Ground-truth odometry, identity `map→odom` | **Assumed** (D-010) |
| Navigation, path planning | Nav2 (NavFn + Regulated Pure Pursuit, static map) | Real software, simulated robot |
| CNC axes in Gazebo | Follow LinuxCNC feedback (`JointPositionController`) | **Kinematic** (D-008) |
| Door, vise jaw (chuck) | Gazebo joints commanded from LinuxCNC outputs; sensors computed from joint position | **Kinematic** |
| Loader, part transfer, part carried on the AMR | Visual slide + `set_pose` | **Kinematic** (D-032) |
| Workpiece seating error | Seeded random per part (`cell_layout.yaml`), or fixed per job | **Modelled** |
| Camera | Truth + bias + seeded noise + validity | **Sensor model, not CV** (D-037) |
| Machined geometry | Derived from the toolpath LinuxCNC executed + true tool radius | **Geometric model, not a cutting simulation** (D-033) |
| Inspection gauge | Geometry + seeded noise + injected bias | **Sensor model, not metrology** |
| E-stop | Simulated button in the HAL enable chain → LinuxCNC ESTOP | **Not a certified safety function** |
| Faults | `sim_faults` in the job spec → world condition (D-028) | **Simulation-only injection**; detection is real |

## Frames and units
- World = `map` (m). CNC machine coordinates (mm, LinuxCNC) → `cnc_machine` frame at the spindle-nose home, world (5.000, 2.400, 1.080). Axes are aligned, with no rotation.
- `/cnc/joint_states` = LinuxCNC joint feedback ÷ 1000. Gazebo prismatic joints use the same sign and zero, so no other transform is needed.
- `fixture_nominal` = nominal G54 corner = machine (−20, −15, −160) mm.
- Stock 50 × 40 × 20 mm. Work zero = the corner, on the top surface.
- Stock-top Z for the probe is in machine coordinates with a zero-length-tool reference. The HAL threshold adds the probe length (60 mm).
