set -eu
p=/home/monster/Projects/rl-workspace/.venv/bin/python
export PYTHONDONTWRITEBYTECODE=1
t=tools/tests/g02r1
e=docs/CLASS_CTRL/G02_BATCH01_A_R1/evidence
$p $t/run.py R1
$p $t/compare.py >$e/compare.log
$p $t/loop.py R1
