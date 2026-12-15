set -eu
export ASAN_OPTIONS=detect_leaks=0
b=build/g02r1/strict
c=USER/Component/control_core
e=docs/CLASS_CTRL/G02_BATCH01_A_R1/evidence
t=tools/tests/g02r1
flags='-std=c11 -Wall -Wextra -Werror -pedantic -O1 -g -fsanitize=address,undefined,float-cast-overflow -fno-sanitize-recover=all -fno-omit-frame-pointer -no-pie'
cmake -S $c -B $b -G Ninja -DCMAKE_C_EXTENSIONS=OFF -DCMAKE_C_FLAGS="$flags"
cmake --build $b -j6
ctest --test-dir $b --output-on-failure
cc $flags -isystem $c/tests -I$c/include -I$c/src "$t/boundary.c" $b/libdw_control_core.a -lm -o $b/boundary
$b/boundary
cc $flags -ffunction-sections -Wl,--gc-sections -isystem tools/tests -Itools/tests/g3_stubs -IUSER/APP/attitude -IUSER/APP/motor -IUSER/BSP/bmi088 -IUSER/BSP/dwt -IUSER/Component/eskf -IUSER/Component/transport -IUSER/Component/im6014 $t/imu.c USER/Component/eskf/eskf.c -lm -o $b/imu
$b/imu
a=../../dog_wj-archives/dog_wj_20261213_CLASS_CTRL_G02_Batch01_Independent_Audit
cc $flags -isystem "$a/est" -I$c/include -I$c/src "$t/extra.c" $b/libdw_control_core.a -lm -o $b/extra
$b/extra >$e/common.csv
cc $flags -isystem $c/tests -I$c/include -I$c/src "$t/dwell.c" $b/libdw_control_core.a -lm -o $b/dwell
$b/dwell >$e/dwell.csv
echo 'PASS cohort reset, held samples and restoration'
