#!/bin/bash
# Stop the controller gateway.
set -u
. "$(dirname "$0")/common.sh"
require_cnc_user

if ! pid_alive "$GATEWAY_PIDFILE"; then
    log "gateway not running"; rm -f "$GATEWAY_PIDFILE"; exit 0
fi
PID=$(cat "$GATEWAY_PIDFILE")
kill -TERM "$PID"
for _ in $(seq 1 20); do
    kill -0 "$PID" 2>/dev/null || { rm -f "$GATEWAY_PIDFILE"; log "gateway stopped"; exit 0; }
    sleep 0.25
done
die "gateway (pid $PID) did not stop"
