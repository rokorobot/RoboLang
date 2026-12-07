# Run one acceptance scene on a GPU box set up by box_setup.sh (spec/isaac-backend-v0.1.md, phases 2 and 3):
#
#   bash backends/isaac_os/scripts/run_scene.sh SCENE OUT_DIR
#   EXP=backends/isaac_os/scripts/exp_wbc_response.py bash backends/isaac_os/scripts/run_scene.sh e_park_amr OUT_DIR
#
# The stand-in starts supported; the controller's start-up routine moves the held robot to its pose, holds it 60 s and
# enables the WBC; the launcher then sets the stand-in free; the task runs; the stand-in stops first, then the launcher
# stops the controller (V8: the controller is the balance while the robot stands).
set -uo pipefail
SCENE=$1 OUT=$(mkdir -p "$2" && cd "$2" && pwd)
REPO="$(cd "$(dirname "$0")/../../.." && pwd)"
ISAAC_ROOT="${ISAAC_ROOT:-/workspace/isaac-os}"
G1_ASSETS="${G1_ASSETS:-/opt/g1-assets}"
export G1_ASSETS CYCLONEDDS_HOME="$G1_ASSETS/cyclonedds" MUJOCO_GL="${MUJOCO_GL:-egl}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-7}" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
set +u; source /opt/ros2_jazzy/install/setup.bash; set -u
UNITREE_LIB=$(ls -d "$ISAAC_ROOT"/.cache/cpm/unitree_sdk2/*/thirdparty/lib/x86_64 | head -1)

cd "$OUT"
python3 -m robolang_g1.scenes "$SCENE" --out "$OUT" > scene_info.json || { echo "scene $SCENE: not valid"; exit 2; }
read -r SOURCE TASK BINDS < <(python3 -c "
import json; i = json.load(open('scene_info.json'))
print(i['source'], i['task'], ' '.join(f'--bind {k}={v}' for k, v in i['bind'].items()))")
[ -f "$SOURCE" ] || SOURCE="$REPO/$SOURCE"

python3 -m robolang_isaac.sim --site scene.json --run-dir "$OUT/run" --oracle "$OUT/oracle.jsonl" > sim.log 2>&1 &
SIM=$!
# The oracle holds only the latest state: keep the pelvis track (5 Hz) for the evidence. Ground truth, never read by the
# executor.
python3 -c "
import json, os, sys, time
while os.path.exists('/proc/$SIM'):
    try:
        o = json.load(open('oracle.jsonl'))
        print(json.dumps({'t': o['sim_time'], 'pelvis': o['pelvis'],
                          'stance': o['stance']['model'], 'fallen': o.get('fallen')}), flush=True)
    except (OSError, ValueError, KeyError):
        pass
    time.sleep(0.2)
" > trajectory.jsonl 2>/dev/null &
sleep 5
(cd "$ISAAC_ROOT" && exec python3 -m robolang_isaac.controller \
  --exe build/wbc_g1_ros2/applications/wbc_g1_ros2/wbc_g1_ros2 \
  --config-path applications/wbc_g1_ros2/config/wbc_g1_robolang_sim.yaml \
  --unitree-lib "$UNITREE_LIB" --log "$OUT/controller.log" --record "$OUT/controller.json") > launcher.log 2>&1 &
LAUNCHER=$!
for _ in $(seq 240); do [ -f controller.json ] && break; kill -0 $LAUNCHER 2>/dev/null || break; sleep 1; done
if [ -f controller.json ]; then
  sleep "${SETTLE_S:-5}"  # the robot stands free a moment before the task
  if [ -n "${EXP:-}" ]; then  # an experiment instead of the task (EXP=path/to/script.py, run with OUT_DIR)
    timeout 2400 python3 "$REPO/$EXP" "$OUT" > exp.log 2>&1
    echo "exp exit $?"
  else
  # shellcheck disable=SC2086
  timeout 900 python3 -m robolang_isaac.cli "$SOURCE" --task "$TASK" --site site.json $BINDS --out record.json \
    --controller-record controller.json > cli.log 2>&1
  echo "cli exit $?"
  fi
else
  echo "the controller never enabled the robot (launcher.log, controller.log)"
fi
kill -INT $SIM; wait $SIM
kill -TERM $LAUNCHER 2>/dev/null  # the launcher stops the controller once the stand-in is gone (and only then)
wait $LAUNCHER
python3 -c "
import json; r = json.load(open('record.json'))
print(json.dumps({k: r.get(k) for k in ('status', 'code', 'failure', 'goal')}, default=str)[:600])" 2>/dev/null || true
