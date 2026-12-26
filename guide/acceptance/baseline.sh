#!/bin/bash
# From any directory in the original workspace. No ROS node, actuator or network.
set -euo pipefail
cd "$(dirname "$0")/../.."
if [[ ${1:-} != --inside ]]; then
    exec bash tools/run_system_ros.sh bash guide/acceptance/baseline.sh --inside
fi
export PYTHONPATH="$PWD/src/rm_bnrobot_function/src:$PWD/src/rm_bnrobot_sim/scripts:$PYTHONPATH"
export PYTHONDONTWRITEBYTECODE=1
p=docs/handoff_technical_plan_20261226/offline
/usr/bin/python3 -B -c 'import std_msgs, rclpy, rm_mts_map, rm_task_agent'
for suite in src/rm_mts_map/test src/rm_semantic_memory/test src/rm_semantic_navigation/test src/rm_task_agent/test src/rm_visual_perception/test tools/test; do
    echo "SUITE $suite"
    /usr/bin/python3 -B -m unittest discover -s "$suite" -p 'test_*.py' -v
done
echo "SUITE $p"
/usr/bin/python3 -B "$p/test_policy.py"
/usr/bin/python3 -B "$p/build_models.py" | cmp - "$p/models.json"
/usr/bin/python3 -B "$p/demo.py" | cmp - "$p/demo_result.json"
/usr/bin/python3 -B "$p/timing_study.py" | cmp - "$p/timing_study.json"
echo 'BASELINE_OK (legacy tests + offline examples only)'
