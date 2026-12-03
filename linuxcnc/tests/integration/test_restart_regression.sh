#!/bin/bash
# INTEGRATION regression for DEV_JOURNAL J-011 (stale tool table after LinuxCNC restart).
# Real LinuxCNC + gateway. Changes T1 radius, restarts LinuxCNC (which reloads the default
# tool table), and checks that the gateway reports the NEW session's tool table.
set -u
. "$(dirname "$0")/../../scripts/common.sh"
G=$GATEWAY_URL
j() { python3 -c "import json,sys; d=json.load(sys.stdin); print($1)"; }
post() { python3 - "$G$1" "$2" <<'PY'
import json, sys, urllib.request
r = urllib.request.Request(sys.argv[1], data=sys.argv[2].encode(), method="POST", headers={"Content-Type": "application/json"})
print(urllib.request.urlopen(r, timeout=60).read().decode())
PY
}
diam() { curl -s -m 5 "$G/offsets" | j "[t['diameter_mm'] for t in d['result']['tool']['table'] if t['tool']==1][0]"; }

post /machine/enable '{}' >/dev/null || die "enable failed"
post /offsets/tool '{"tool":1,"radius_mm":2.98}' >/dev/null || die "tool set failed"
[ "$(diam)" = "5.96" ] || die "precondition: expected 5.96, got $(diam)"
"$ROOT/scripts/stop_linuxcnc.sh" >/dev/null && "$ROOT/scripts/start_linuxcnc.sh" >/dev/null || die "restart failed"
for _ in $(seq 1 30); do
    [ "$(curl -s -m 2 "$G/health" | j "d['result']['controller_connected']" 2>/dev/null)" = "True" ] && break
    sleep 0.5
done
D=$(diam)
if [ "$D" = "6.0" ]; then echo "PASS restart regression: gateway reports fresh tool table (D=$D)"; exit 0; fi
echo "FAIL restart regression: gateway reports D=$D, expected 6.0 (stale tool data?)"; exit 1
