#!/bin/bash
# Stop the CNC demo LinuxCNC simulation (SIGTERM to the display stub => clean shutdown).
set -u
. "$(dirname "$0")/common.sh"
require_cnc_user

if ! pid_alive "$DISPLAY_PIDFILE"; then
    log "LinuxCNC (CNC demo) not running"; exit 0
fi
kill -TERM "$(cat "$DISPLAY_PIDFILE")"
for _ in $(seq 1 40); do
    [ -f "$LOCKFILE" ] || { log "LinuxCNC stopped"; exit 0; }
    sleep 0.5
done
die "LinuxCNC still shutting down after 20 s (lock $LOCKFILE present)"
