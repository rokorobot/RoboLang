# K5 (decision 0051 section 5, spec/isaac-backend-v0.1.md): arm targets from outside the graph. Sets the box up (unless
# SKIP_SETUP=1), then runs exp_arm_reach.py twice on fresh sessions. From the repository root, as root:
#
#   bash backends/isaac_os/scripts/k5.sh > /workspace/k5.log 2>&1
set -uo pipefail
cd "$(dirname "$0")/../../.."
S=backends/isaac_os/scripts
pkill -f '[r]obolang_isaac' ; pkill -f '[w]bc_g1_ros2' ; sleep 1  # leftovers of an earlier run (phase 2b)
if [ "${SKIP_SETUP:-0}" != 1 ]; then
  echo "== setup $(date -u +%T)"; bash $S/box_setup.sh > /workspace/setup.log 2>&1; tail -3 /workspace/setup.log
fi
for i in 1 2; do
  echo "== k5 run $i $(date -u +%T)"
  EXP=$S/exp_arm_reach.py bash $S/run_scene.sh e_park_amr /workspace/out/k5_$i
  tail -3 /workspace/out/k5_$i/exp.log
  grep -h 'RoboLang:' /workspace/out/k5_$i/controller.log 2>/dev/null | sort | uniq -c
done
echo "== done $(date -u +%T)"
