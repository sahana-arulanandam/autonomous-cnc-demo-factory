#!/bin/bash
# [TASK]TASK wrapper (J-013): runs milltask as a child and records HOW it ended, which LinuxCNC's own
# logs do not (a SIGBUS/SIGKILL leaves no trace there). The launcher stops TASK with
# `pidof -x milltask` + TERM, which reaches the child directly; TERM to the wrapper is forwarded.
LOG=/home/cnc/cnc_demo/run/logs/milltask_exit.log
mkdir -p "$(dirname "$LOG")"
milltask "$@" &
CHILD=$!
echo "$(date -Is) milltask started pid $CHILD" >> "$LOG"
trap 'kill -TERM "$CHILD" 2>/dev/null' TERM INT
rc=0
while kill -0 "$CHILD" 2>/dev/null; do wait "$CHILD"; rc=$?; done
sig=""; [ "$rc" -gt 128 ] && sig=" signal=SIG$(kill -l $((rc - 128)) 2>/dev/null)"
lock=present; [ -f /tmp/linuxcnc.lock ] || lock=absent
echo "$(date -Is) milltask pid $CHILD exited rc=$rc$sig (lockfile $lock at exit)" >> "$LOG"
exit "$rc"
