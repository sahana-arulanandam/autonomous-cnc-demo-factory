#!/bin/bash
# Stop the controller side (gateway, then LinuxCNC). Run INSIDE linuxcnc-trixie as user cnc.
D="$(dirname "$0")"
"$D/stop_gateway.sh"
"$D/stop_linuxcnc.sh"
