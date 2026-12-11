#!/usr/bin/env python3
"""Test G4 production control and V2 serialization against independent vectors."""
import argparse
import json
import subprocess
import sys
from pathlib import Path
import tempfile

from test_g2 import ROOT, TESTS, compile_run

SAN = ('-fsanitize=undefined,float-cast-overflow', '-fno-sanitize-recover=all')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--evidence', type=Path, default=ROOT / 'build/G4-evidence')
    args = parser.parse_args()
    args.evidence.mkdir(parents=True, exist_ok=True)
    u = ROOT / 'USER'
    im, pd, periodic, protocol = (u / f'Component/{name}'
                                   for name in ('im6014', 'pd', 'periodic', 'network'))
    with tempfile.TemporaryDirectory() as tmp:
        golden = json.loads((ROOT / 'docs/G4/udp_v2_golden.json').read_text())
        tool = ROOT / 'tools/network/mcu_udp_v2.py'
        wire = Path(tmp) / 'golden.bin'
        wire.write_bytes(b''.join(bytes.fromhex(golden[name]['hex']) for name in ('state', 'target')))
        for name in golden:
            decoded = subprocess.check_output([sys.executable, '-B', tool, 'decode', golden[name]['hex']], text=True)
            assert json.loads(decoded) == golden[name]['decoded']
        compile_run(Path(tmp) / 'codec', [TESTS/'g4_codec.c', protocol/'mcu_udp.c'],
                    [protocol], wire, defines=SAN)
        motor_sources = [im / 'im6014.c', pd / 'pd.c', periodic / 'app_periodic.c', protocol / 'mcu_udp.c']
        motor_headers = [TESTS / 'g3_stubs', TESTS, u / 'APP/motor', u / 'APP/network',
                         u / 'APP/attitude', u / 'APP/remote', im, pd, periodic, protocol,
                         u / 'BSP/dwt', u / 'Tests/g2', u / 'Component/transport', u / 'BSP/bmi088',
                         u / 'BSP/usb', u / 'Component/eskf', u / 'Component/sbus', u / 'BSP/sbus_uart']
        compile_run(Path(tmp) / 'integration', [TESTS / 'g4_integration.c', *motor_sources],
                    motor_headers, args.evidence / 'trajectory.csv', defines=SAN)
        compile_run(Path(tmp) / 'g4_1', [TESTS / 'g4_1.c', *motor_sources], motor_headers, defines=SAN)
        compile_run(Path(tmp) / 'hw_r01', [TESTS / 'hw_r01_motor.c', *motor_sources], motor_headers, defines=SAN)
        usb = u / 'BSP/usb'
        compile_run(Path(tmp) / 'usb',
                    [TESTS / 'g4_usb_ecm.c', usb / 'usb_ecm.c'],
                    [TESTS / 'g4_usb_stubs', TESTS / 'g3_stubs', usb], defines=SAN)
        lw = u / 'Component/lwIP/src'
        sources = ('init def inet_chksum ip mem memp netif pbuf stats sys timeouts udp '
                   'ipv4/etharp ipv4/icmp ipv4/ip4 ipv4/ip4_addr').split()
        compile_run(Path(tmp) / 'ethernet',
                    [TESTS / 'g4_ethernet.c', protocol / 'network_transport.c',
                     lw / 'netif/ethernet.c', *(lw / ('core/' + name + '.c') for name in sources)],
                    [protocol, u / 'BSP/usb', lw / 'include'],
                    defines=SAN)


if __name__ == '__main__':
    main()
