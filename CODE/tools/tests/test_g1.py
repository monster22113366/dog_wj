#!/usr/bin/env python3
"""Offline checks for the G1 scheduler, real RTT C ring, O01 and capture CLI."""
import argparse
import binascii
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

ROOT = Path(__file__).resolve().parents[2]
TOOLS = ROOT / 'tools' / 'telemetry'
sys.path[:0] = [str(TOOLS), str(ROOT / 'tools')]
import capture
from protocol import INVALID_TIME, WireDecoder
from session import Session


def command(*args, capture_output=True):
    return subprocess.run(args, check=True, text=True, cwd=ROOT, capture_output=capture_output)


class G1Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.work = tempfile.TemporaryDirectory()
        cls.addClassCleanup(cls.work.cleanup)
        cls.directory = Path(cls.work.name)
        cls.generated = cls.directory / 'generated'
        command(sys.executable, '-B', TOOLS / 'generate.py', '--out', cls.generated)
        user = ROOT / 'USER'
        transport = user / 'Component/transport'
        segger = user / 'Component/SEGGER_RTT/RTT'
        telemetry = user / 'Component/telemetry'
        periodic = user / 'Component/periodic'
        compile_command = [
            os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror',
            '-D_sdata=g1_data_start', '-D_edata=g1_data_end',
        ]
        for inc in (ROOT / 'tools/tests/g3_stubs', cls.generated, transport, segger, telemetry, periodic, user / 'APP/observer',
                    user / 'BSP/dwt', user / 'APP/motor', user / 'Component/im6014',
                    user / 'APP/attitude', user / 'BSP/bmi088', user / 'Component/eskf',
                    user / 'APP/remote', user / 'Component/sbus',
                    user / 'BSP/sbus_uart'):
            compile_command += ['-I', inc]
        exe = cls.directory / 'g1_logic'
        command(*compile_command, ROOT / 'tools/tests/g1_logic.c', segger / 'SEGGER_RTT.c',
                transport / 'rtt_transport.c', periodic / 'app_periodic.c',
                telemetry / 'telemetry.c', cls.generated / 'telemetry_generated.c', '-o', exe)
        raw = cls.directory / 'raw.bin'
        command(exe, raw, capture_output=False)
        cls.raw = raw.read_bytes()
        cls.schema = json.loads((cls.generated / 'schema.json').read_text())
        cls.crc = binascii.crc32(b'G1-testdata')

    def test_full_wire_round_trip(self):
        session = Session(self.schema, dict(elf_flash_crc32=self.crc, next_system_sequence=0))
        frames = []
        for start in range(0, len(self.raw), 13):
            frames.extend(session.feed(self.raw[start:start + 13]))
        list(session.feed(b'', final=True))
        self.assertEqual(session.identity, 'matched')
        self.assertIsNone(session.problem)
        self.assertEqual(sum(session.errors.values()), 0)
        self.assertTrue(any(row.sequence_delta and row.sequence_delta > 1 for row in frames))
        self.assertTrue(any(row.timestamp_us == INVALID_TIME for row in frames))
        self.assertEqual([row.timestamp_us for row in frames if row.group_id == 0][:4],
                         [90000, 190000, 290000, 390000])
        stamps = [row.timestamp_us for row in frames if row.group_id == 0]
        self.assertEqual(stamps[-3:], [INVALID_TIME, 700000, INVALID_TIME])
        metrics = next(row.fields for row in frames if row.group_id == 1)
        self.assertEqual(metrics['core_hz'], 550000000)
        self.assertEqual(metrics['started'], 1)

    def test_damaged_frame_and_wrong_firmware(self):
        corrupt = bytearray(self.raw)
        corrupt[19] ^= 0x80
        wire = WireDecoder()
        self.assertTrue(list(wire.feed(corrupt, final=True)))
        self.assertEqual(wire.errors['crc'], 1)
        session = Session(self.schema, dict(elf_flash_crc32=self.crc ^ 1, next_system_sequence=0))
        self.assertFalse(list(session.feed(self.raw)))
        self.assertIn('flash image mismatch', session.problem)

    def test_generated_registry_errors(self):
        invalid = self.directory / 'invalid.json'
        out = self.directory / 'invalid-out'
        config = json.loads((TOOLS / 'telemetry_config.json').read_text())
        config['groups'][1]['hz'] = 101
        invalid.write_text(json.dumps(config))
        tried = subprocess.run([sys.executable, '-B', TOOLS / 'generate.py',
                                '--config', invalid, '--out', out], text=True, capture_output=True)
        self.assertNotEqual(tried.returncode, 0)
        self.assertIn('g1 rate', tried.stderr)
        self.assertFalse((out / 'telemetry_generated.c').exists())

    def test_thread_registration_with_and_without_probe(self):
        user = ROOT / 'USER'
        registry = user / 'APP/thread'
        exe = self.directory / 'g1_threads'
        for flags in ([], ['-DG1_SELF_TEST'], ['-DG4_NETWORK'], ['-DG4_NETWORK', '-DG1_SELF_TEST']):
            command(os.environ.get('CC', 'cc'), '-std=gnu11', '-Wall', '-Wextra', '-Werror', *flags,
                    '-I', registry, '-I', user / 'BSP/rtthread', '-isystem', user / 'Component/RT-Thread/include',
                    ROOT / 'tools/tests/g1_threads.c', registry / 'app_thread.c', '-o', exe)
            command(exe, capture_output=False)

    def test_cli_help_and_real_elf_identity(self):
        help_text = command(sys.executable, '-B', TOOLS / 'capture.py', '--help').stdout
        self.assertIn('--probe {cmsis-dap,jlink}', help_text)
        self.assertIn('--down-hex', help_text)
        self.assertIn('directory', command(sys.executable, '-B', TOOLS / 'analyze.py', '--help').stdout)
        prefix = os.environ.get('DOG_WJ_TEST_ARM_PREFIX', 'G3')
        for image in ('Debug', 'Release', 'SelfTest', 'SelfTest-Release'):
            sha, crc, address = capture.elf_identity(ROOT / 'build' / f'{prefix}-{image}' / 'dog_wj.elf')
            self.assertEqual(len(sha), 64)
            self.assertTrue(0 <= crc <= 0xffffffff)
            self.assertTrue(0x20000000 <= address < 0x2001fc00)

    def run_mock_capture(self, disconnect, wrong_identity=False, corrupt=False, timeout=False):
        raw = self.raw
        if corrupt:
            damaged = bytearray(raw)
            damaged[19] ^= 0x80
            raw = bytes(damaged)
        if timeout:
            raw = b''

        class MockRtt:
            def __init__(self, **kwargs):
                self.sent = b''
                self.data = raw
                self.closed = False

            def start(self, logpath, timeout, cancelled, watermark_address):
                return 0

            def write(self, data):
                if self.data:
                    raise AssertionError('downlink before System was read')
                self.sent += data

            def read(self):
                if timeout:
                    return None
                if self.data:
                    block, self.data = self.data, b''
                    return block
                if not disconnect:
                    signal.raise_signal(signal.SIGINT)
                return b''

            def exited(self):
                return False

            def close(self):
                self.closed = True

        probe = MockRtt()
        output = self.directory / ('disconnect' if disconnect else 'success')
        args = argparse.Namespace(elf=ROOT/'build/G1-Debug/dog_wj.elf',
            schema=self.generated/'schema.json', name='g1_mock', output=output,
            openocd='mock', swd_khz=4000, poll_ms=10, port=9090, serial=None,
            probe='cmsis-dap', down_hex='a5 5a', timeout=.002 if timeout else 1)
        expected_crc = self.crc ^ 1 if wrong_identity else self.crc
        with (
            patch.object(capture, 'OpenOcdRtt', return_value=probe),
            patch.object(capture, 'elf_identity', return_value=('test', expected_crc, 0x20000440)),
        ):
            self.assertEqual(capture.capture(args), int(disconnect or wrong_identity or corrupt or timeout))
        if wrong_identity or corrupt or timeout:
            self.assertEqual(probe.sent, b'')
            self.assertTrue(probe.closed)
            return
        self.assertEqual(probe.sent, bytes.fromhex('a55a'))
        self.assertTrue(probe.closed)
        directory = next(path for path in output.iterdir() if path.is_dir())
        metadata = json.loads((directory / 'metadata.json').read_text())
        self.assertEqual(metadata['identity'], 'matched')
        self.assertEqual(metadata['end_reason'], 'error' if disconnect else 'Ctrl+C')
        self.assertEqual((directory / 'raw.bin').read_bytes(), raw)
        with zipfile.ZipFile(directory.with_suffix('.zip')) as archive:
            self.assertIsNone(archive.testzip())
            self.assertTrue(any(name.endswith('data/g1.csv') for name in archive.namelist()))
        if disconnect:
            self.assertIn('RTT connection closed', metadata['error'])

    def test_cli_archive_on_ctrl_c(self):
        self.run_mock_capture(disconnect=False)

    def test_cli_archive_on_disconnect(self):
        self.run_mock_capture(disconnect=True)

    def test_cli_wrong_identity_sends_no_bytes(self):
        self.run_mock_capture(disconnect=False, wrong_identity=True)

    def test_cli_corrupt_frame_sends_no_bytes(self):
        self.run_mock_capture(disconnect=False, corrupt=True)

    def test_cli_handshake_timeout_sends_no_bytes(self):
        self.run_mock_capture(disconnect=False, timeout=True)


if __name__ == '__main__':
    unittest.main(verbosity=2)
