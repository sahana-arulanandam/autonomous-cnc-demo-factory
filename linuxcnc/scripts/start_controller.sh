#!/bin/bash
# One command for the controller side (run INSIDE linuxcnc-trixie as user cnc):
#   ~/cnc_demo/scripts/start_controller.sh [--gui] [--keep-state]
# Starts LinuxCNC (optionally with the AXIS GUI) and the controller gateway on :5200.
set -e
D="$(dirname "$0")"
"$D/start_linuxcnc.sh" "$@"
"$D/start_gateway.sh"
for _ in $(seq 1 20); do
    curl -s -m 2 http://127.0.0.1:5200/health | grep -q '"controller_connected": true' && {
        echo "controller ready: gateway http://127.0.0.1:5200 connected to LinuxCNC"; exit 0; }
    sleep 0.5
done
echo "gateway up but not connected to LinuxCNC yet; check: curl -s http://127.0.0.1:5200/health" >&2; exit 1
