#!/usr/bin/env bash
# Usage: svc.sh start|stop|status <service>|all
# Background services with PID files + process groups (never pattern kills: --pid=host, J-006).
# Logs: /root/cnc_demo/logs/<service>.log
source /root/cnc_demo/scripts/env.sh
RUN=$CNC_DEMO/run; LOGS=$CNC_DEMO/logs; mkdir -p $RUN $LOGS
SHARE=$CNC_DEMO/ros2_ws/install
ORDER="job_manager bridge sim nav cell"
cmd_for() {
  case $1 in
    bridge) echo "ros2 run cnc_bridge cnc_bridge --ros-args --params-file $SHARE/cnc_bridge/share/cnc_bridge/config/cnc_bridge.yaml" ;;
    sim)    echo "ros2 launch cell_sim sim.launch.py" ;;
    nav)    echo "ros2 launch amr_navigation nav.launch.py" ;;
    cell)   echo "ros2 launch factory_bringup cell_nodes.launch.py" ;;
    full)   echo "ros2 launch factory_bringup cell.launch.py ${FULL_ARGS:-}" ;;   # whole ROS side incl. GUIs (normally run in a terminal)
    job_manager) echo "$CNC_DEMO/job_manager/.venv/bin/python -m uvicorn app:app --app-dir $CNC_DEMO/job_manager --host 0.0.0.0 --port 8000" ;;
    *) return 1 ;;
  esac
}
alive() { [ -f $RUN/$1.pid ] && kill -0 "$(cat $RUN/$1.pid)" 2>/dev/null; }
start() {
  local c; c=$(cmd_for $1) || { echo "unknown service $1"; return 2; }
  if alive $1; then echo "$1: already running (pid $(cat $RUN/$1.pid))"; return 0; fi
  echo "=== $(date +%T) start" >> $LOGS/$1.log
  ( exec setsid $c ) < /dev/null >> $LOGS/$1.log 2>&1 &
  echo $! > $RUN/$1.pid
  sleep 1.5
  if alive $1; then echo "$1: started (pid $(cat $RUN/$1.pid), log logs/$1.log)"
  else echo "$1: FAILED to start; last log lines:"; tail -15 $LOGS/$1.log; return 1; fi
}
stop() {
  alive $1 || { rm -f $RUN/$1.pid; echo "$1: not running"; return 0; }
  local pid; pid=$(cat $RUN/$1.pid)
  kill -INT -- -"$pid" 2>/dev/null
  for _ in $(seq 1 80); do kill -0 "$pid" 2>/dev/null || break; sleep 0.1; done
  kill -0 "$pid" 2>/dev/null && { kill -TERM -- -"$pid" 2>/dev/null; sleep 1; kill -KILL -- -"$pid" 2>/dev/null; }
  rm -f $RUN/$1.pid; echo "$1: stopped"
}
status() { if alive $1; then echo "$1: running (pid $(cat $RUN/$1.pid))"; else echo "$1: stopped"; fi; }
ACTION=$1; shift
TARGETS=${*:-all}; [ "$TARGETS" = all ] && TARGETS=$ORDER
[ "$ACTION" = stop ] && [ "$*" = all -o -z "$*" ] && TARGETS=$(echo $ORDER | tr ' ' '\n' | tac | tr '\n' ' ')
RC=0; for t in $TARGETS; do $ACTION $t || RC=1; done; exit $RC
