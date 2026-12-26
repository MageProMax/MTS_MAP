#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/.."
export PYTHONPATH="/usr/lib/python3/dist-packages:$PWD/src/rm_mts_map:$PWD/src/rm_semantic_memory:$PWD/src/rm_semantic_navigation:$PWD/src/rm_task_agent:$PWD/src/rm_visual_perception:$PWD/src/rm_bnrobot_function/src:$PWD/src/rm_bnrobot_sim/scripts:${PYTHONPATH:-}"
for suite in src/rm_mts_map/test src/rm_semantic_memory/test src/rm_semantic_navigation/test src/rm_task_agent/test src/rm_visual_perception/test tools/test; do
  /usr/bin/python3 -m unittest discover -s "$suite" -p 'test_*.py' -v
done
