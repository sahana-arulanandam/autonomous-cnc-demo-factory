#!/bin/bash
# Run LinuxCNC-side tests.  usage: run_tests.sh [unit|integration|restart|all]   (default: all)
# restart: restarts LinuxCNC (regression for stale tool data across sessions).
# Unit tests need nothing running. Integration tests need LinuxCNC + gateway running.
set -u
. "$(dirname "$0")/common.sh"
cd "$ROOT"
TIER=${1:-all}
RC=0
if [ "$TIER" = unit ] || [ "$TIER" = all ]; then
    log "UNIT tests (no LinuxCNC)"
    python3 -m unittest -v tests/unit/test_iomap_validate.py || RC=1
fi
if [ "$TIER" = integration ] || [ "$TIER" = all ]; then
    http_ok "$GATEWAY_URL/health" || die "gateway not running: scripts/start_linuxcnc.sh && scripts/start_gateway.sh"
    log "INTEGRATION tests (real LinuxCNC + gateway)"
    python3 -m unittest -v tests/integration/test_gateway_linuxcnc.py || RC=1
fi
if [ "$TIER" = restart ] || [ "$TIER" = all ]; then
    log "INTEGRATION restart regression (restarts LinuxCNC)"
    tests/integration/test_restart_regression.sh || RC=1
fi
exit $RC
