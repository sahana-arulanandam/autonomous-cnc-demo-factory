#!/usr/bin/env bash
# One-time (idempotent) setup of the ROS side: job-manager venv + colcon build.
# Run inside the ROS 2 container:  /root/cnc_demo/scripts/setup.sh
set -euo pipefail
CNC_DEMO=${CNC_DEMO:-/root/cnc_demo}
VENV=$CNC_DEMO/job_manager/.venv
if [ ! -x "$VENV/bin/python" ]; then
    echo "[setup] creating $VENV (with system site packages: rclpy is not needed, requests/yaml are)"
    python3 -m venv --system-site-packages "$VENV"
fi
"$VENV/bin/pip" install --quiet -r "$CNC_DEMO/job_manager/requirements.txt"
echo "[setup] job manager deps: $("$VENV/bin/python" -c 'import fastapi, uvicorn; print("fastapi", fastapi.__version__, "uvicorn", uvicorn.__version__)')"
"$CNC_DEMO/scripts/build.sh"
echo "[setup] done. Next: source $CNC_DEMO/scripts/env.sh"
