set -eu
export DW_BUILD_PREFIX=${1:-r2-g02r1-final} DW_EVIDENCE=docs/CLASS_CTRL/G02_BATCH01_A_R1/evidence
/home/monster/Projects/rl-workspace/.venv/bin/python -B tools/tests/class_ctrl.py
mkdir -p "$DW_EVIDENCE/offline-logs"
cp build/"$DW_BUILD_PREFIX"-check/*.log "$DW_EVIDENCE/offline-logs/"
