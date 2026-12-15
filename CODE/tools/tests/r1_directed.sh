#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")/../.."
c=USER/Component/control_core
fixtures=docs/CLASS_CTRL/G01_A_R1/evidence
out=${DW_DIRECTED_EVIDENCE:-$fixtures}
b=${DW_DIRECTED_BUILD:-build/r1-directed}
mkdir -p "$b" "$out"
mapfile -t sources < <(find "$c/src" -name '*.c' | sort)
for test in kf_contact parameter_binding modes;do
 source="$fixtures/corrected/$test.c"; if [ "$test" = modes ]; then source=tools/tests/phase_modes.c; fi
 cc -std=c11 -O2 -fsanitize=undefined -fno-sanitize-recover=all -I"$c/include" -I"$c/src" "$source" "${sources[@]}" -lm -o "$b/$test"
 (cd "$b"; "./$test") >"$out/after-$test.log"
done
incs=(tools/tests/g3_stubs USER/APP/{control,motor,attitude,remote} USER/BSP/{bmi088,sbus_uart} USER/Component/{control_core/include,im6014,transport,sbus,eskf})
cc -std=c11 -O2 -fsanitize=undefined -fno-sanitize-recover=all "${incs[@]/#/-I}" "$fixtures/corrected/clock_alignment.c" USER/APP/control/app_control.c "${sources[@]}" -lm -o "$b/clock"
"$b/clock" > "$out/after-clock.log"
# Preserve the independent 2000-case QP checks without running old bug assertions.
cat > "$b/qp.c" <<SRC
#define main audit_original_main
#include "$PWD/$fixtures/dot/scheme/cases.c"
#undef main
int main(void){check_qp();check_revalidate();return 0;}
SRC
mapfile -t qpsources < <(find "$c/src" -name '*.c' ! -name actuate.c | sort)
cc -std=c11 -O2 -fsanitize=undefined -fno-sanitize-recover=all -I"$c/include" -I"$c/src" "$b/qp.c" "${qpsources[@]}" -lm -o "$b/qp"
"$b/qp" > "$out/after-qp.log"
