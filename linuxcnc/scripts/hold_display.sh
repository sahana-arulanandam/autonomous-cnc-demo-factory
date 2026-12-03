#!/bin/sh
# Headless stand-in for a LinuxCNC GUI ([DISPLAY]DISPLAY in cnc_demo.ini).
# LinuxCNC stays up while this runs; SIGTERM to it => clean LinuxCNC shutdown.
PIDFILE=/home/cnc/cnc_demo/run/linuxcnc_display.pid
echo $$ > "$PIDFILE"
trap 'rm -f "$PIDFILE"; exit 0' TERM INT
while :; do sleep 1; done
