# Phase 2, second run (spec/isaac-backend-v0.1.md): set the box up, measure the WBC's motion model, check the /cmd_vel
# watchdog, then run e_park_amr with the measured model. From the repository root, as root:
#
#   bash backends/isaac_os/scripts/phase2b.sh > /workspace/phase2b.log 2>&1
set -uo pipefail
cd "$(dirname "$0")/../../.."
S=backends/isaac_os/scripts
echo "== setup $(date -u +%T)"; bash $S/box_setup.sh > /workspace/setup.log 2>&1; tail -3 /workspace/setup.log
echo "== response $(date -u +%T)"; EXP=$S/exp_wbc_response.py bash $S/run_scene.sh e_park_amr /workspace/out/response
tail -5 /workspace/out/response/exp.log
if [ -f /workspace/out/response/exp/wbc_motion.json ]; then
  cp /workspace/out/response/exp/wbc_motion.json backends/isaac_os/robolang_isaac/wbc_motion.json
fi
echo "== watchdog $(date -u +%T)"; EXP=$S/check_watchdog.py bash $S/run_scene.sh e_park_amr /workspace/out/watchdog
tail -2 /workspace/out/watchdog/exp.log
echo "== park $(date -u +%T)"; bash $S/run_scene.sh e_park_amr /workspace/out/park
tail -2 /workspace/out/park/cli.log
echo "== done $(date -u +%T)"
