#!/bin/sh
# Dev loop: write the local-module config to your machine and restart the module so it runs the
# code in this folder. Needs `viam login`. Usage: tools/push_local.sh <part-id>  (GRIPPER=1 tools/push_local.sh <part-id> adds the arm and gripper)
set -e
cd `dirname $0`/..
PART=${1:?usage: tools/push_local.sh <part-id>}
python3 tools/make_config.py ${GRIPPER:+--gripper} ${DEBUG_CAMS:+--debug-cams} --out /tmp/paint-a-maze-local.json >/dev/null
venv/bin/python tools/set_config.py "$PART" /tmp/paint-a-maze-local.json
