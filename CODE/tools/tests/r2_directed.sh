#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
c=USER/Component/control_core
out=docs/CLASS_CTRL/G01_A_R2/evidence
b=build/r2-directed
cmake -S "$c" -B "$b" -G Ninja -DCMAKE_BUILD_TYPE=Debug '-DCMAKE_C_FLAGS=-fsanitize=undefined,float-cast-overflow -fno-sanitize-recover=all' >"$out/directed-build.log" 2>&1
cmake --build "$b" -j6 >>"$out/directed-build.log" 2>&1
ctest --test-dir "$b" -V >"$out/r2-ctest.log" 2>&1
flags=(-std=c11 -O2 -fsanitize=undefined,float-cast-overflow -fno-sanitize-recover=all -I"$c/include" -I"$c/src")
for input in dot/gait/audit_gait.c audit_gait_corrected.c dot/root/diagnostic_identity.c diagnostic_identity_corrected.c;do
 name=$(basename "$input" .c)
 if [[ "$input" == dot/* ]];then name="original-$name";fi
 cc "${flags[@]}" "$out/$input" "$b/libdw_control_core.a" -lm -o "$b/$name"
 "$b/$name" >"$out/$name.log"
done
