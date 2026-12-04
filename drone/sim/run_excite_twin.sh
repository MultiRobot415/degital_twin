#!/usr/bin/env bash
# Run excite_random (the same ROS node as on the real Tello) against the Isaac Sim twin
# with the identified Tello model, and record a video (green = reference velocity,
# blue = actual velocity).   2026-12-03
#
#   bash ~/research/drone/sim/run_excite_twin.sh [seconds] [label] [extra args for excite_random]
#   e.g. bash run_excite_twin.sh 15 twin_arx
#        bash run_excite_twin.sh 30 twin_gentle --gentle
# Output: ~/iseita_twin/videos/<time>_<label>.mp4, log npz in ~/research/drone/ros2_ws/log/excite_random/
set +u   # ROS の setup.bash は未定義の変数を参照するので -u にしない
# このスクリプトが置かれた作業コピーの根（~/research でも ~/research_restructure でも動くように）
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export DRONE_LOG_ROOT=${DRONE_LOG_ROOT:-$ROOT/drone/ros2_ws/log}
SEC=${1:-15}
LABEL=${2:-twin_arx}
shift $(( $# > 2 ? 2 : $# ))
EXTRA="$*"
STAMP=$(date +%Y%m%d_%H%M%S)
OUT=$HOME/iseita_twin/videos/${STAMP}_${LABEL}.mp4
mkdir -p "$HOME/iseita_twin/videos" "$HOME/iseita_twin/logs"
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash

(
  source "$HOME/env_isaaclab/bin/activate"
  exec python -u "$ROOT/drone/sim/tello_sim.py" --headless --realtime --dyn-model tello_arx \
      --record "$OUT" --record-seconds "$SEC" $SIM_EXTRA
) > "$HOME/iseita_twin/logs/${STAMP}_sim_${LABEL}.log" 2>&1 &
SIM=$!
trap 'kill -INT $SIM 2>/dev/null; sleep 5; kill -9 $SIM 2>/dev/null' EXIT   # exec なので $SIM は Isaac Sim 本体

source "$ROOT/drone/ros2_ws/install/setup.bash"
echo "waiting for /tello/pose from Isaac Sim ..."
until timeout 3 ros2 topic echo --once /tello/pose >/dev/null 2>&1; do
  kill -0 $SIM 2>/dev/null || { echo "Isaac Sim exited; see ~/iseita_twin/logs/${STAMP}_sim_${LABEL}.log"; exit 1; }
  sleep 2
done
sleep 3
( sleep 2; echo; sleep $((SEC + 5)); echo q ) | \
  ros2 run tello_experiments excite_random --duration "$SEC" --label "$LABEL" $EXTRA

echo "waiting for the video ..."
for _ in $(seq 1 60); do
  [ -s "$OUT" ] && break
  sleep 2
done
grep -E "recorded|velocity model|Error|error" "$HOME/iseita_twin/logs/${STAMP}_sim_${LABEL}.log" | tail -5
ls -la "$OUT" 2>/dev/null || echo "no video (frames may be in ${OUT%.mp4}_frames)"
