# Phase 4, second development run (docs/evidence/isaac-backend-phase4-dev.md, "Next"): set the box up, measure the WBC's
# motion model again with the arms in the G1 pose (default_joint_positions), then the five tasks whose moves went astray,
# each with its pelvis track. From the repository root, as root:
#
#   bash backends/isaac_os/scripts/phase4b.sh > /workspace/phase4b.log 2>&1
set -uo pipefail
cd "$(dirname "$0")/../../.."
S=backends/isaac_os/scripts
echo "== setup $(date -u +%T)"; bash $S/box_setup.sh > /workspace/setup.log 2>&1; tail -3 /workspace/setup.log
echo "== response $(date -u +%T)"; EXP=$S/exp_wbc_response.py bash $S/run_scene.sh e_park_amr /workspace/out/response
tail -4 /workspace/out/response/exp.log
if [ -f /workspace/out/response/exp/wbc_motion.json ]; then
  cp backends/isaac_os/robolang_isaac/wbc_motion.json /workspace/wbc_motion.phase2b.json
  cp /workspace/out/response/exp/wbc_motion.json backends/isaac_os/robolang_isaac/wbc_motion.json
  pip install -q --no-deps -e backends/isaac_os > /dev/null 2>&1
fi
echo "== tasks $(date -u +%T)"
SKIP_SETUP=1 bash $S/phase4.sh --repeats 1 --retries 1 \
  --only a_sort_three,l_vial_hold,l_vial_to_fridge,w_split_boxes,w_carry_hold
echo "== done $(date -u +%T)"
