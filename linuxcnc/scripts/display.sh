#!/bin/sh
# [DISPLAY]DISPLAY program of cnc_demo.ini. One INI for both modes (the gateway checks that LinuxCNC runs
# OUR config): run/display_mode = "axis" -> LinuxCNC's AXIS GUI, otherwise the headless hold script (D-001).
# exec keeps the PID, so stop_linuxcnc.sh's SIGTERM reaches AXIS / the hold script directly.
RUN=/home/cnc/cnc_demo/run
echo $$ > "$RUN/linuxcnc_display.pid"
if [ "$(cat "$RUN/display_mode" 2>/dev/null)" = axis ]; then
    exec axis "$@"
fi
exec /home/cnc/cnc_demo/scripts/hold_display.sh "$@"
