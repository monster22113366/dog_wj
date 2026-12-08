"""Start one local OpenOCD channel-0 RTT session for a supplied ELF."""
import os
from pathlib import Path
import re
import socket
import subprocess
import time


def check_available(port):
    for comm in Path('/proc').glob('[0-9]*/comm'):
        try:
            if comm.read_text().strip() in ('openocd', 'openocd-wide', 'openocd-eager', 'openocd-rosys'):
                raise RuntimeError('an OpenOCD instance is already running')
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    with socket.socket() as probe:
        probe.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            probe.bind(('127.0.0.1', port))
        except OSError as exc:
            raise RuntimeError(f'local OpenOCD port {port} unavailable') from exc


class OpenOcdRtt:
    def __init__(self, *, openocd, elf, probe, serial, port, swd_khz, poll_ms):
        self.port = port
        self.proc = None
        self.sock = None
        self.env = dict(os.environ, G1_RTT_ELF=str(elf.resolve()))
        self.command = [
            openocd, '-c', 'gdb_port disabled', '-c', 'tcl_port disabled',
            '-c', 'telnet_port disabled', '-c', 'set FIRMWARE_PATH [env G1_RTT_ELF]',
            '-c', f'set RTT_PORT {port}', '-c', f'set SWD_KHZ {swd_khz}',
            '-c', f'set RTT_POLL_MS {poll_ms}', '-c', f'set RTT_PROBE {probe}',
        ]
        if serial:
            self.env['G1_RTT_SERIAL'] = serial
            self.command += ['-c', 'set RTT_SERIAL [env G1_RTT_SERIAL]']
        self.command += ['-f', str(Path(__file__).with_suffix('.cfg'))]

    def start(self, logpath, timeout, cancelled, watermark_address=None):
        check_available(self.port)
        command = self.command.copy()
        marker = '0' if watermark_address is None else (
            f'[lindex [[target current] read_memory 0x{watermark_address:x} 32 1] 0]'
        )
        command += ['-c', f'echo "G1_RTT_READY {marker}"']
        with logpath.open('wb') as log:
            self.proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                         env=self.env, start_new_session=True)
        deadline = time.monotonic() + timeout
        while not cancelled():
            if self.exited():
                raise RuntimeError(f'OpenOCD exited with {self.proc.returncode}; see {logpath.name}')
            match = re.search(rb'^G1_RTT_READY (0x[0-9a-fA-F]+|[0-9]+)\s*$',
                              logpath.read_bytes(), re.M)
            if match:
                self.sock = socket.create_connection(('127.0.0.1', self.port), timeout=1)
                self.sock.settimeout(0.15)
                return int(match[1], 0)
            if time.monotonic() >= deadline:
                raise TimeoutError('OpenOCD startup or SWD read timed out')
            time.sleep(0.04)
        return None

    def read(self):
        try:
            return self.sock.recv(65536)
        except socket.timeout:
            return None

    def write(self, data):
        self.sock.sendall(data)

    def exited(self):
        return self.proc.poll() is not None

    def close(self):
        if self.sock is not None:
            self.sock.close()
        if self.proc is not None and self.proc.poll() is None:
            self.proc.terminate()
            try:
                self.proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
