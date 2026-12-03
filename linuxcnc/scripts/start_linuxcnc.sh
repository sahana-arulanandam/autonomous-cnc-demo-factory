#!/bin/bash
# Start the CNC demo LinuxCNC simulation.
#   --gui          open LinuxCNC's AXIS GUI (needs the X display; error dialogs then appear on screen)
#   --keep-state   keep run/cnc_demo.var (work offsets) and run/tool.tbl from last run
set -u
. "$(dirname "$0")/common.sh"
require_cnc_user

KEEP=0; GUI=0
for a in "$@"; do
    case $a in --keep-state) KEEP=1 ;; --gui) GUI=1 ;; *) die "unknown option $a (use --gui, --keep-state)" ;; esac
done

if pid_alive "$DISPLAY_PIDFILE" && linuxcnc_up; then
    log "LinuxCNC already running (display pid $(cat "$DISPLAY_PIDFILE"))"; exit 0
fi
if [ -f "$LOCKFILE" ] && ! ps -eo comm= | grep -qxE "milltask|rtapi_app"; then
    # Container /tmp survives a host reboot / container restart, LinuxCNC does not (J-020).
    log "removing stale $LOCKFILE (no milltask/rtapi_app process exists)"
    rm -f "$LOCKFILE"
fi
if ! ps -eo comm= | grep -qxE "milltask|rtapi_app|linuxcncsvr|io"; then
    # No LinuxCNC is running, so any LinuxCNC shared memory is left over from one that was killed without its
    # cleanup (e.g. container restart; with --ipc host the segments outlive the container). Reusing it makes the
    # new session inherit stale NML serial numbers: every task->IO command then times out after 5 s and no command
    # ever reports done (J-035). Keys: NML buffers 1001-1005 (linuxcnc.nml), motion 100, HAL "HAL2", RTAPI "HHL4".
    for key in 0x000003e9 0x000003ea 0x000003eb 0x000003ec 0x000003ed 0x00000064 0x48414c32 0x48484c34; do
        if ipcs -m | awk '{print $1}' | grep -qx "$key"; then
            log "removing stale LinuxCNC shared memory key $key (no LinuxCNC process exists)"
            ipcrm -M "$key" || die "could not remove stale shared memory key $key (owner: $(ipcs -m | awk -v k=$key '$1==k{print $3}'))"
        fi
    done
fi
if [ -f "$LOCKFILE" ]; then
    die "$LOCKFILE exists but our LinuxCNC is not running. Another LinuxCNC instance (e.g. sim.axis) may be up. Stop it first, or remove the stale lock if nothing is running."
fi

# Deterministic start state unless asked otherwise
if [ $KEEP -eq 0 ] || [ ! -f "$RUN/cnc_demo.var" ]; then cp "$ROOT/config/cnc_demo.var.default" "$RUN/cnc_demo.var"; fi
if [ $KEEP -eq 0 ] || [ ! -f "$RUN/tool.tbl" ]; then cp "$ROOT/config/tool.tbl.default" "$RUN/tool.tbl"; fi

python3 "$ROOT/gateway/iomap.py" "$ROOT/config/io_map.yaml" "$GEN" || die "I/O map generation failed"

if [ $GUI -eq 1 ]; then
    [ -n "${DISPLAY:-}" ] || die "--gui needs DISPLAY (the container normally exports DISPLAY=:0)"
    echo axis > "$RUN/display_mode"; ENVCMD="env"
else
    # headless: DISPLAY must be unset, otherwise LinuxCNC pops Tk error dialogs on the host desktop
    echo headless > "$RUN/display_mode"; ENVCMD="env -u DISPLAY"
fi
log "starting LinuxCNC (config/cnc_demo.ini, display: $(cat "$RUN/display_mode"))"
# Redirect the WHOLE background subshell and exec: otherwise the subshell keeps the
# caller's stderr open for LinuxCNC's lifetime and `start_linuxcnc.sh 2>&1 | ...` hangs (J-016).
( cd "$ROOT/config" && exec $ENVCMD setsid linuxcnc "$ROOT/config/cnc_demo.ini" ) \
      </dev/null >"$LOGS/linuxcnc.out" 2>&1 &

for _ in $(seq 1 60); do
    if pid_alive "$DISPLAY_PIDFILE" && linuxcnc_up; then
        log "LinuxCNC up (display pid $(cat "$DISPLAY_PIDFILE"))"; exit 0
    fi
    sleep 0.5
done
echo "---- newest /tmp/linuxcnc.debug.* (errors) ----" >&2
DBG=$(ls -t /tmp/linuxcnc.debug.* 2>/dev/null | head -1)
[ -n "$DBG" ] && grep -vE '^\+|^$' "$DBG" | tail -20 >&2
die "LinuxCNC did not come up within 30 s"
