# Phase 4: the motion model with longer forward bursts, then the acceptance run (spec/isaac-backend-v0.1.md, "Phase 4";
# docs/evidence/isaac-backend-phase4-dev.md). From the repository root, as root:
#
#   bash backends/isaac_os/scripts/phase4c.sh > /workspace/phase4c.log 2>&1
#
# 1. set-up; 2. the WBC's motion model, three repeats, with this backend's extra forward bursts; 3. l_vial_to_fridge
# once (its run counts in the acceptance run); 4. only if it SUCCEEDED: the acceptance run (resumable: rerun with
# SKIP_SETUP=1 SKIP_MODEL=1 after an interruption).
set -uo pipefail
cd "$(dirname "$0")/../../.."
S=backends/isaac_os/scripts
if [ -z "${SKIP_SETUP:-}" ]; then
  echo "== setup $(date -u +%T)"; bash $S/box_setup.sh > /workspace/setup.log 2>&1; tail -3 /workspace/setup.log
fi
if [ -z "${SKIP_MODEL:-}" ]; then
  echo "== response $(date -u +%T)"
  EXP_REPEATS=3 EXP=$S/exp_wbc_response.py bash $S/run_scene.sh e_park_amr /workspace/out/response
  tail -6 /workspace/out/response/exp.log
  if [ ! -f /workspace/out/response/exp/wbc_motion.json ]; then echo "== no motion model: stop"; exit 1; fi
  cp backends/isaac_os/robolang_isaac/wbc_motion.json /workspace/wbc_motion.before.json
  cp /workspace/out/response/exp/wbc_motion.json backends/isaac_os/robolang_isaac/wbc_motion.json
fi
echo "== check $(date -u +%T)"
SKIP_SETUP=1 bash $S/phase4.sh --repeats 1 --retries 0 --only l_vial_to_fridge
if ! grep -q '"succeeded": true' /workspace/phase4.run/l_vial_to_fridge_1/result.json; then
  echo "== l_vial_to_fridge did not succeed: the acceptance run is not started"; exit 1
fi
echo "== acceptance $(date -u +%T)"
SKIP_SETUP=1 bash $S/phase4.sh --repeats 3 --retries 2
echo "== done $(date -u +%T)"
