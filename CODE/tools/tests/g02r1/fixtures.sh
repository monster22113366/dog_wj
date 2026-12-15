set -eu
a=../../dog_wj-archives/dog_wj_20261213_CLASS_CTRL_G02_Batch01_Independent_Audit
e=docs/CLASS_CTRL/G02_BATCH01_A_R1/evidence
b=build/g02r1
name=$1
d=$b/est$name
mkdir -p "$d/raw"
mkdir -p "$d/input"; cp "$a/est/input/"*csv* "$d/input/"
mkdir -p "$d/oldsrc"; cp "$b/G01/CODE/USER/Component/eskf/"*.[ch] "$d/oldsrc/"
root=..
if [ "$name" = Batch01 ]; then root=$b/A_Batch01; fi
u=$root/CODE/USER
c=$u/Component/control_core
cc -std=c11 -O2 -I$c/include -I$c/src "$a/est/kf_test.c" $b/sim$name/bin/core/libdw_control_core.a -lm -o "$d/kf"
"$d/kf" >"$e/$name-kf.csv"
cc -O2 -ffunction-sections -Wl,--gc-sections -Itools/tests -Itools/tests/g3_stubs -I$u/APP/attitude -I$u/APP/motor -I$u/BSP/bmi088 -I$u/BSP/dwt -I$u/Component/eskf -I$u/Component/transport -I$u/Component/im6014 "$a/est/eskf_mcu_timing.c" "$u/Component/eskf/eskf.c" -lm -o "$d/mcu"
"$d/mcu" >"$e/$name-mcu.log"
python3 -B "$a/est/eskf_audit.py" "$root" "$d" >"$d/eskf.log"
cp "$d/eskf_summary.csv" "$e/$name-eskf.csv"
