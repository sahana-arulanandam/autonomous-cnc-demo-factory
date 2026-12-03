#!/usr/bin/env bash
# Usage: run_tests.sh unit|bridge|sim|e2e
#   unit   : no ROS graph needed (mocked gateway labelled as MOCK; pure logic; source rules)
#   bridge : real cnc_bridge + gateway + LinuxCNC; the test plays the world  -> world must be STOPPED (svc.sh stop cell nav sim)
#   sim    : + Gazebo + cell_sim (world nodes play the world)                 -> svc.sh start bridge sim, cell IDLE
#   e2e    : the whole cell through the job manager (~40 min)                 -> svc.sh start all, cell IDLE
set -o pipefail
source /root/cnc_demo/scripts/env.sh
cd $CNC_DEMO
gw_up() { curl -s -m 2 http://127.0.0.1:5200/health | grep -q '"controller_connected": true' || { echo "gateway/LinuxCNC not up"; exit 2; }; }
case ${1:-unit} in
  unit)   echo "== UNIT"; python3 -m pytest -q -p no:cacheprovider tests/unit ;;
  bridge) gw_up; echo "== INTEGRATION (bridge tier)"; python3 -m pytest -v -p no:cacheprovider tests/integration/test_bridge_ros.py ;;
  sim)    gw_up; echo "== SIMULATION tier"; python3 -m pytest -v -p no:cacheprovider tests/integration/test_sim_cell.py ;;
  e2e)    gw_up; echo "== END-TO-END"; python3 -m pytest -v -p no:cacheprovider tests/e2e/test_e2e_cell.py ;;
  *) echo "usage: $0 unit|bridge|sim|e2e"; exit 2 ;;
esac
