#!/bin/bash
# Start the controller gateway (HTTP :5200; :5005 is LinuxCNC NML, J-008) in the background.
set -u
. "$(dirname "$0")/common.sh"
require_cnc_user

if pid_alive "$GATEWAY_PIDFILE"; then
    log "gateway already running (pid $(cat "$GATEWAY_PIDFILE"))"; exit 0
fi
cd "$ROOT/gateway"
env -u DISPLAY setsid python3 server.py --config "$ROOT/config/gateway.yaml" \
    </dev/null >"$LOGS/gateway.out" 2>&1 &
echo $! > "$GATEWAY_PIDFILE"
for _ in $(seq 1 20); do
    http_ok "$GATEWAY_URL/health" && { log "gateway up at $GATEWAY_URL (pid $(cat "$GATEWAY_PIDFILE"))"; exit 0; }
    pid_alive "$GATEWAY_PIDFILE" || break
    sleep 0.5
done
tail -20 "$LOGS/gateway.out" >&2
die "gateway did not start"
