#!/usr/bin/env bash
# Safety filter (shield_filter_node, mode sem4) with the relative-position CVAE against the
# Isaac Sim twin (identified Tello model), nominal = straight to a goal behind an obstacle.
# Records a video (green = reference velocity sent to the drone, blue = actual velocity).  2026-12-03
#
#   bash ~/research/drone/sim/run_filter_twin.sh [correction=strict] [dbar=0.015] [tag] [vmax=0.15] [ctx_input=sent]
# env: MODE=sem4|nominal(plain CBF, d=0)|none(no filter, nominal goes straight to /cmd_vel)
#      NOM=goal(P control, nominal_goal.py)|gnn(GNN policy h2_base x0.3, nominal_gnn.py)
# Output: ~/iseita_twin/videos/<time>_<tag>.mp4, node log in ~/iseita_twin/logs/node_<tag>/
set +u   # ROS の setup.bash は未定義の変数を参照するので -u にしない
# このスクリプトが置かれた作業コピーの根（~/research でも ~/research_restructure でも動くように）
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
export DRONE_LOG_ROOT=${DRONE_LOG_ROOT:-$ROOT/drone/ros2_ws/log}
CORR=${1:-strict}
DBAR=${2:-0.015}
TAG=${3:-filter_${CORR}}
VMAX=${4:-0.15}
CTX=${5:-sent}   # 窓の過去の入力の欄：sent（実際に送った入力）/ nominal
MODE=${MODE:-sem4}
NOM=${NOM:-goal}
STAMP=$(date +%Y%m%d_%H%M%S)
OUT=$HOME/iseita_twin/videos/${STAMP}_${TAG}.mp4
LOG=$HOME/iseita_twin/logs
mkdir -p "$HOME/iseita_twin/videos" "$LOG"
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source "$ROOT/drone/ros2_ws/install/setup.bash"
PY=$HOME/env_isaaclab/bin/python
(
  exec $PY -u "$ROOT/drone/sim/tello_sim.py" --headless --realtime --dyn-model tello_arx \
      --record "$OUT" --record-seconds 22 --floor-marks 0.5 0.85
) > "$LOG/${STAMP}_sim_${TAG}.log" 2>&1 &
SIM=$!
trap 'kill -INT $NODE $SIM 2>/dev/null; sleep 5; kill -9 $SIM 2>/dev/null' EXIT
for i in $(seq 1 180); do grep -q "ready (rigid body" "$LOG/${STAMP}_sim_${TAG}.log" && break; sleep 1; done
sleep 3
NOM_TOPIC=/cmd_vel_nom
if [ "$MODE" = none ]; then
  NOM_TOPIC=/cmd_vel; NODE=
else
$PY -u "$ROOT/drone/ros2_ws/src/msdtcbf_safety/msdtcbf_safety/shield_filter_node.py" --ros-args \
  -p mode:=$MODE -p shield_path:=$HOME/shield_hw/shield_reproduction \
  -p cvae_path:=$HOME/shield_hw/shield_reproduction/models/cvae_rel_dec_L4.pth \
  -p context_len:=4 -p ctx_include_current:=true -p ctx_input:=$CTX \
  -p obstacles:="[0.7, 0.0, 0.15]" -p robot_radius:=0.15 -p u_max:=0.2 \
  -p fixed_alpha:=-1.0 -p correction:=$CORR -p dbar:=$DBAR -p P:=0.05 \
  -p log_root:=$LOG/node_$TAG > "$LOG/${STAMP}_node_${TAG}.log" 2>&1 &
NODE=$!
fi
sleep 4
if [ "$NOM" = gnn ]; then
  GNN_LOG=$LOG/${STAMP}_gnn_${TAG}.npz timeout 24 $PY "$ROOT/drone/ros2_ws/src/msdtcbf_nominal/msdtcbf_nominal/nominal_gnn.py" 1.35 0.02 22 "0.7,0.0,0.15" $(python3 -c "print($VMAX/0.5)") $NOM_TOPIC > "$LOG/${STAMP}_cmd_${TAG}.log" 2>&1
else
  timeout 24 $PY "$ROOT/drone/ros2_ws/src/msdtcbf_nominal/msdtcbf_nominal/nominal_goal.py" 1.35 0.02 22 $VMAX > "$LOG/${STAMP}_cmd_${TAG}.log" 2>&1
fi
sleep 2
[ -n "$NODE" ] && kill -INT $NODE; sleep 3
for _ in $(seq 1 30); do [ -s "$OUT" ] && break; sleep 2; done
grep -E "recorded|velocity model" "$LOG/${STAMP}_sim_${TAG}.log" | tail -2
grep -E "Seminar4|Traceback|Error|error" "$LOG/${STAMP}_node_${TAG}.log" | head -5
ls -la "$OUT" 2>/dev/null || echo "no video"
