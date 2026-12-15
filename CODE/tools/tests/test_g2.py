#!/usr/bin/env python3
"""Exercise original RS485 BSP against HAL stubs and the motor pipeline against SDK vectors."""
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parents[2]
TESTS = ROOT / 'tools/tests'
O01 = ROOT / 'tools/telemetry'
sys.path.insert(0, str(O01))
from protocol import SchemaDecoder

def compile_run(output, sources, includes, *arguments, defines=()):
    command = [os.environ.get('CC', 'cc'), '-std=c11', '-O2', '-Wall', '-Wextra', '-Werror', *defines]
    includes=[*includes,ROOT/'USER/Component/control_core/include']
    for path in includes:
        command += ['-I', path]
    subprocess.run([*command, *sources, '-lm', '-o', output], check=True)
    subprocess.run([output, *arguments], check=True)

def main():
    with tempfile.TemporaryDirectory() as work:
        out = Path(work)
        user = ROOT / 'USER'
        rs485 = user / 'BSP/rs485'
        compile_run(out/'rs485', [TESTS/'g2_rs485.c', rs485/'rs485.c', user/'BSP/system/uart_callbacks.c'],
                    [TESTS/'g2_stubs', user/'BSP/dwt', rs485, user/'Component/transport'])
        generated = out/'generated'
        subprocess.run([sys.executable, '-B', O01/'generate.py', '--out', generated], check=True)
        app, im, pd = (user / p for p in ('APP/motor', 'Component/im6014', 'Component/pd'))
        schema = json.loads((generated/'schema.json').read_text())
        for flags in ((), ('-DG2_SELF_TEST',)):
            raw = out/'motor.bin'
            compile_run(out/'motor', [TESTS/'g2_motor.c',
                         im/'im6014.c', pd/'pd.c', generated/'telemetry_generated.c'],
                        [generated, TESTS/'g3_stubs', user/'APP/observer', user/'Component/telemetry', app, im, pd,
                         user/'Component/transport', user/'Component/periodic', user/'BSP/dwt', user/'Tests/g2',
                         user/'APP/attitude', user/'BSP/bmi088', user/'Component/eskf',
                         user/'APP/remote', user/'Component/sbus', user/'BSP/sbus_uart'],
                        raw, defines=(*flags, '-ffunction-sections', '-Wl,--gc-sections'))
            decoder = SchemaDecoder(schema)
            frames = list(decoder.feed(raw.read_bytes(), final=True))
            ids = [group['id'] for group in schema['groups'] if group['id'] >= 2]
            assert not any(decoder.errors.values()) and [row.group_id for row in frames] == ids
            historical = {row.group_id: row.fields for row in frames if row.group_id < 8}
            assert sorted(historical) == list(range(2, 8))
            ctrl, joints, feedback = (historical[i] for i in (2, 3, 5))
            assert ctrl['mode'] == 1 and ctrl['calibrated'] == 1 and ctrl['valid'] == 0xfff
            assert abs(joints['q.FR_roll'] - .1) < 1e-6 and feedback['voltage.FL_knee_motor'] == 48
            assert feedback['rotor_torque.FR_roll'] > 0 > feedback['rotor_torque.FR_hip']
        print('PASS: JSON-generated MCU payloads decoded by Python O01 for both builds')

if __name__ == '__main__':
    main()
