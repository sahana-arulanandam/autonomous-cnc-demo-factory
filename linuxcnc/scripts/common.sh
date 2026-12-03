# Shared helpers for CNC demo LinuxCNC-side scripts. Source, don't execute.
ROOT=/home/cnc/cnc_demo
RUN=$ROOT/run
LOGS=$RUN/logs
GEN=$RUN/generated
LOCKFILE=/tmp/linuxcnc.lock
DISPLAY_PIDFILE=$RUN/linuxcnc_display.pid
GATEWAY_PIDFILE=$RUN/gateway.pid
GATEWAY_URL=http://127.0.0.1:5200

export HOME=${HOME:-/home/cnc}
[ "$HOME" = "/root" ] && export HOME=/home/cnc
mkdir -p "$RUN" "$LOGS" "$GEN"

log() { echo "[$(date +%H:%M:%S)] $*"; }
die() { echo "[$(date +%H:%M:%S)] ERROR: $*" >&2; exit 1; }

require_cnc_user() {
    [ "$(id -un)" = "cnc" ] || die "run as user cnc (docker exec -u cnc linuxcnc-trixie ...)"
}

pid_alive() {  # pid_alive <pidfile>
    [ -f "$1" ] && kill -0 "$(cat "$1")" 2>/dev/null
}

linuxcnc_up() {  # NML status channel answers
    python3 -c 'import linuxcnc; s=linuxcnc.stat(); s.poll()' >/dev/null 2>&1
}

http_ok() {  # http_ok <url>
    python3 -c "import urllib.request,sys; urllib.request.urlopen(sys.argv[1], timeout=2)" "$1" >/dev/null 2>&1
}
