"""Start a local OpenOCD RTT reader and archive an experiment on Ctrl+C."""
import argparse
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import re
import signal
import struct
import subprocess
import sys
import time
import zlib

from analyze import analyze, save_json
from protocol import layouts
from session import Session

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from transport.openocd_rtt import OpenOcdRtt


def utc():
    return dt.datetime.now(dt.timezone.utc).isoformat()


def elf_identity(path):
    blob = path.read_bytes()
    if blob[:6] != b'\x7fELF\x01\x01':
        raise ValueError('expected little-endian ELF32')
    offset, = struct.unpack_from('<I',blob,28)
    size, count = struct.unpack_from('<HH',blob,42)
    symbols = subprocess.check_output(['arm-none-eabi-nm','-P','--defined-only',path],text=True)
    wanted = {'telemetry_system', 'g_pfnVectors', '__flash_resident_end__', '_sidata', '_edata', '_sdata'}
    addresses = {s[0]: int(s[2], 16) for line in symbols.splitlines()
                 if (s := line.split()) and s[0] in wanted}
    if addresses.keys() != wanted:
        raise ValueError('ELF is missing O01 symbols: ' + ', '.join(sorted(wanted - addresses.keys())))
    initialized = addresses['_sidata']
    data_end = initialized + addresses['_edata'] - addresses['_sdata']
    ranges = ((addresses['g_pfnVectors'], addresses['__flash_resident_end__']),
              (initialized, data_end))
    if not 0x08000000 == ranges[0][0] < ranges[0][1] <= initialized <= data_end <= 0x08100000:
        raise ValueError('ELF flash identity spans are invalid')
    loads = []
    for i in range(count):
        kind, fileoff, _, phys, length, *_ = struct.unpack_from('<8I', blob, offset + i * size)
        if kind == 1 and length:
            loads.append((phys, length, fileoff))
    crc = 0
    for start, end in ranges:
        pos = start
        for phys, length, fileoff in sorted(loads):
            first, last = max(start, phys), min(end, phys + length)
            if first >= last:
                continue
            if first != pos or fileoff + last - phys > len(blob):
                raise ValueError('noncontiguous/truncated ELF flash load image')
            crc = zlib.crc32(blob[fileoff + first - phys:fileoff + last - phys], crc)
            pos = last
        if pos != end:
            raise ValueError('incomplete ELF flash load image')
    return hashlib.sha256(blob).hexdigest(), crc, addresses['telemetry_system']


def capture(args):
    sha, crc, watermark_addr = elf_identity(args.elf)
    schema_path = args.schema or args.elf.parent/'telemetry/schema.json'
    schema_bytes = schema_path.read_bytes()
    schema = json.loads(schema_bytes)
    layouts(schema)
    if not re.fullmatch(r'[\w.-]{1,80}',args.name):
        raise ValueError('use a short experiment name without path separators')
    if not 1 <= args.port <= 65535:
        raise ValueError('invalid RTT port')
    if min(args.swd_khz, args.poll_ms) < 1:
        raise ValueError('SWD clock and RTT polling interval must be positive')
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    down = bytes.fromhex(args.down_hex) if args.down_hex else b''
    if len(down) > 15:
        raise ValueError('Up to 15 bytes fit in the Down 0 test ring')

    def git(*cmd):
        p = subprocess.run(['git','-C',ROOT,*cmd],text=True,capture_output=True)
        return p.stdout.strip() if p.returncode == 0 else None
    directory = args.output/(dt.datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'_'+args.name)
    directory.mkdir(parents=True,exist_ok=False)
    (directory/'schema.json').write_bytes(schema_bytes)
    status = git('status','--porcelain')
    meta = dict(name=args.name,start_utc=utc(),stop_requested_utc=None,end_utc=None,git_commit=git('rev-parse','HEAD'),
                git_dirty=None if status is None else bool(status),elf=str(args.elf.resolve()),
                elf_sha256=sha,elf_flash_crc32=crc,config=schema['config'],protocol=schema['version'],
                schema_fingerprint=schema['fingerprint'],control_hz=schema['control_hz'],
                groups={g['name']:dict(enabled=g['enabled'],hz=g['hz']) for g in schema['groups']},
                swd_khz=args.swd_khz,physical_swd_hz=None,poll_ms=args.poll_ms,
                openocd=args.openocd,rtt_port=args.port,probe=args.probe,probe_serial=args.serial,
                down_hex=down.hex(),
                next_system_sequence=None,end_reason='starting',error=None)
    save_json(directory/'metadata.json',meta)
    stopping = None

    def stop(signum, frame):
        nonlocal stopping
        if stopping is None:
            stopping = time.monotonic()
            meta['stop_requested_utc'] = utc()

    transport = OpenOcdRtt(openocd=args.openocd, elf=args.elf, probe=args.probe, serial=args.serial,
                           port=args.port, swd_khz=args.swd_khz, poll_ms=args.poll_ms)
    total = valid = 0
    previous = signal.signal(signal.SIGINT, stop)
    logpath = directory / 'openocd.log'
    logpath.touch()
    try:
        with (directory / 'raw.bin').open('xb', buffering=0) as raw:
            print(f'Waiting for OpenOCD on localhost:{args.port} → {directory}', flush=True)
            watermark = transport.start(logpath, args.timeout, lambda: stopping is not None,
                                        watermark_address=watermark_addr)
            meta['next_system_sequence'] = watermark
            session = Session(schema,meta)
            save_json(directory/'metadata.json',meta)
            last_status = last_system = time.monotonic()
            down_pending = bool(down)
            while watermark is not None and (stopping is None or time.monotonic()-stopping < 0.4):
                block = transport.read()
                now = time.monotonic()
                if stopping is None and now-last_system > args.timeout:
                    reason = 'System heartbeat interrupted; session continuity unknown' if valid else 'no fresh matching System frame'
                    raise TimeoutError(reason)
                if block == b'':
                    if stopping is not None:
                        break
                    raise ConnectionError('RTT connection closed')
                if block:
                    raw.write(block)
                    total += len(block)
                    for frame in session.feed(block):
                        if frame.group_id == 0:
                            last_system = time.monotonic()
                        if valid == 0:
                            meta['valid_start_received_utc'] = utc()
                        valid += 1
                    if session.problem:
                        raise ValueError(session.problem)
                    if down_pending and any(session.errors.values()):
                        raise ValueError('RTT frame validation failed before downlink')
                    if down_pending and stopping is None and session.start is not None:
                        transport.write(down)
                        down_pending = False
                if transport.exited() and stopping is None:
                    raise ConnectionError('OpenOCD exited during capture')
                if now-last_status >= 1:
                    print(f'{total} bytes, {valid} accepted frames, identity {session.identity}',flush=True)
                    last_status = now
            meta['end_reason'] = 'Ctrl+C'
    except (OSError, RuntimeError, ValueError) as e:
        meta.update(end_reason='error',error=str(e))
        print(str(e),file=sys.stderr)
    finally:
        meta.update(end_utc=utc(),received_bytes=total)
        transport.close()
        save_json(directory/'metadata.json',meta)
        signal.signal(signal.SIGINT,previous)
    try:
        print(analyze(directory),flush=True)
    except Exception as exc:
        print(f'Offline analysis failed in {directory}: {exc}',file=sys.stderr)
        return 2
    return int(meta['end_reason'] == 'error')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--name',required=True)
    parser.add_argument('--elf', type=Path, default=ROOT/'build/class-Debug/dog_wj.elf')
    parser.add_argument('--schema', type=Path, help='default: telemetry/schema.json beside ELF')
    parser.add_argument('--output', type=Path, default=ROOT/'build/captures')
    parser.add_argument('--openocd', default='openocd')
    parser.add_argument('--probe', choices=('cmsis-dap', 'jlink'), default='cmsis-dap')
    parser.add_argument('--swd-khz', type=int, default=4000, help='requested SWD clock in kHz')
    parser.add_argument('--poll-ms',type=int,default=10,help='RTT polling interval in milliseconds')
    parser.add_argument('--port',type=int,default=9090)
    parser.add_argument('--serial', help='probe serial number')
    parser.add_argument('--down-hex', help='optional Down 0 bytes for G1_SELF_TEST')
    parser.add_argument('--timeout',type=float,default=12)
    args = parser.parse_args()
    try:
        sys.exit(capture(args))
    except (OSError, ValueError, KeyError, struct.error, subprocess.CalledProcessError) as exc:
        parser.error(str(exc))
