#!/bin/bash
set -e
cd "$(dirname "$0")"
export PATH="/opt/vita/aorta/bin:$PATH"
export ZENOH_SESSION_CONFIG_URI=/opt/vita/aorta/edu/edu_session.json5
source /opt/vita/ros/humble/setup.bash
source /opt/vita/aorta/ros/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=178 ROS_LOCALHOST_ONLY=1
export PYTHONPATH="$PWD/lib:$PYTHONPATH" OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
umask 077
if [[ "${1:-}" == speak-test ]]; then
  shift
  exec python3 -Bu voice_test.py "$@"
fi
exec python3 -Bu app.py "$@"
