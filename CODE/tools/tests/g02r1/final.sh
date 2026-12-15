set -eu
export PYTHONDONTWRITEBYTECODE=1
t=tools/tests/g02r1
p=/home/monster/Projects/rl-workspace/.venv/bin/python
e=docs/CLASS_CTRL/G02_BATCH01_A_R1/evidence
b=build/g02r1
export MPLCONFIGDIR=$PWD/$b/mpl
bash $t/check.sh >$e/sim.log
bash $t/fixtures.sh R1
$p $t/api.py >$e/o01.log
bash $t/strict.sh >$e/strict.log 2>&1
$p $t/metrics.py R1 Batch01 G01 >$e/metrics.log
$p $t/original.py >$e/original.log
