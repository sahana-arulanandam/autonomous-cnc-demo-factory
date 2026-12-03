# Autonomous CNC Demo: controller side

Runs in the LinuxCNC container, where this directory is mounted at `/home/cnc/cnc_demo`. Everything here is LinuxCNC 2.9.4 configuration, G-code, and the gateway (the only code that imports `linuxcnc`/`hal`).

```
config/     cnc_demo.ini, base.hal, io_map.yaml (all I/O pins + fault codes), gateway.yaml,
            tool.tbl.default, cnc_demo.var.default
gateway/    server.py (stdlib HTTP :5200), controller.py (LinuxCNC API), validate.py (rs274), iomap.py
programs/   demo_rect_40x30.ngc; subs/ (door, chuck, probe, cnc_end); cell/ (cell steps); test/; jobs/ (uploaded, ignored)
scripts/    start|stop_controller.sh [--gui] [--keep-state], start|stop_linuxcnc.sh, start|stop_gateway.sh,
            display.sh / hold_display.sh (AXIS or headless), task_wrapper.sh, run_tests.sh
tests/      unit/ (no LinuxCNC), integration/ (real LinuxCNC + gateway, restart regression)
run/        runtime state and logs (ignored)
```

```bash
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/start_controller.sh      # LinuxCNC + gateway
docker compose exec linuxcnc /home/cnc/cnc_demo/scripts/run_tests.sh all
```
API: [../docs/GATEWAY_API.md](../docs/GATEWAY_API.md).
