#!/usr/bin/env python3
"""用独立构造的 V1 帧及可选 Dot 原始采集，验证 O01 断点统计。"""
import argparse
import binascii
import json
from pathlib import Path
import shutil
import struct
import sys
import tempfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'telemetry'))
from analyze import analyze
from protocol import INVALID_TIME, fingerprint

FIRMWARE_CRC = 0x12345678


def group(gid, name, columns, length):
    return dict(id=gid, name=name, enabled=True, hz=10, payload_bytes=length,
                fields=[dict(name=n, type=typ, enabled=True, axes=[]) for n, typ in columns])


def capture(root, name, frames):
    path = root / name
    path.mkdir()
    schema = dict(version=1, producer_order='single_fifo', axes={}, groups=[
        group(0, 'system', [('tag', 'u64'), ('firmware_crc', 'u32'), ('dwt_status', 'u8')], 13),
        group(1, 'probe', [('value', 'u8')], 1),
    ])
    schema['fingerprint'] = fingerprint(schema)
    tag = int(schema['fingerprint'][:16], 16)
    raw = bytearray()
    for gid, seq, stamp, value in frames:
        payload = struct.pack('<QIB', tag, FIRMWARE_CRC, value) if gid == 0 else bytes([value])
        header = struct.pack('<BBHIQ', 1, gid, len(payload), seq, stamp)
        raw += b'\xa5\x5a' + header + payload + struct.pack('<H', binascii.crc_hqx(header + payload, 0xffff))
    (path / 'raw.bin').write_bytes(raw)
    (path / 'schema.json').write_text(json.dumps(schema))
    (path / 'metadata.json').write_text(json.dumps(dict(
        name=name, next_system_sequence=frames[0][1], elf_flash_crc32=FIRMWARE_CRC)))
    (path / 'openocd.log').touch()
    analyze(path)
    assert (path / 'raw.bin').read_bytes() == raw
    return json.loads((path / 'metadata.json').read_text())


def synthetic(root):
    normal = capture(root, 'normal', [
        (0, 0, 0, 1), (1, 0, 0, 1), (1, 1, 50000, 2),
        (0, 1, 100000, 1), (1, 2, 100000, 3),
    ])
    assert normal['groups_observed']['probe']['observed_hz'] == 20
    assert normal['groups_observed']['system']['timestamped_hz'] == 10
    assert normal['mcu_time']['whole_capture_rate'] == 'no_break_observed'

    sequence = capture(root, 'sequence', [
        (0, 0xfffffffe, 0, 1), (1, 0, 10000, 1), (1, 2, 60000, 2),
        (0, 0xffffffff, 100000, 1), (1, 3, 110000, 3), (0, 0, 200000, 1),
        (1, 4, 220000, 4), (0, 2, 400000, 1), (1, 5, 410000, 5),
        (1, 6, 460000, 6), (0, 3, 500000, 1),
    ])
    timing = sequence['mcu_time']
    assert timing['whole_capture_rate'] == 'continuity_unknown' and not timing['breaks']
    gap, = timing['uncertain_intervals']
    assert gap['missing_system_frames'] == 1
    assert gap['last_confirmed_offset'] < gap['signal_offset'] == gap['resume_offset']
    before, after = [s['groups'] for s in timing['segments']]
    assert before['system']['timestamped_frames'] == 3  # 自然回绕和普通组缺帧均不切段
    assert before['system']['last_us'] == 200000 and after['system']['first_us'] == 400000
    assert before['system']['timestamped_hz'] == after['system']['timestamped_hz'] == 10
    assert after['probe']['timestamped_hz'] == 20
    assert all(r['observed_hz'] is None and r['timestamped_hz'] is None
               for r in sequence['groups_observed'].values())

    delayed = capture(root, 'delayed', [
        (0, 0, 0, 1), (1, 0, 10000, 1), (1, 1, 60000, 2), (0, 1, 100000, 1),
        (1, 2, 110000, 3), (1, 3, 111000, 4),
        (0, 3, 120000, 6), (1, 4, 130000, 5), (1, 5, 180000, 6), (0, 4, 220000, 1),
    ])
    timing = delayed['mcu_time']
    assert timing['whole_capture_rate'] == 'unreliable'
    assert delayed['groups_observed']['system']['gaps'] == 1
    assert delayed['groups_observed']['probe']['frames'] == 6
    assert all(x['observed_hz'] is None and x['timestamped_hz'] is None
               for x in delayed['groups_observed'].values())
    assert len(timing['breaks']) == 1 and len(timing['segments']) == 2
    gap = timing['breaks'][0]
    assert gap['last_confirmed_offset'] < gap['signal_offset'] == gap['resume_offset']
    first, last = [seg['groups']['probe'] for seg in timing['segments']]
    assert (first['last_us'], last['first_us']) == (60000, 130000)
    assert first['timestamped_hz'] == last['timestamped_hz'] == 20

    invalid = capture(root, 'invalid', [
        (0, 0, 0, 1), (1, 0, INVALID_TIME, 1), (1, 1, 10000, 2),
        (0, 1, INVALID_TIME, 6), (1, 2, 20000, 3),
        (0, 2, 30000, 1), (1, 3, 40000, 4), (1, 4, 90000, 5),
        (0, 3, INVALID_TIME, 6), (1, 5, 100000, 6),
    ])
    assert invalid['quality']['invalid_timestamps'] == 3
    assert len(invalid['mcu_time']['breaks']) == 2
    assert invalid['mcu_time']['breaks'][-1]['resume_offset'] is None
    assert len(invalid['mcu_time']['segments']) == 2
    assert all('probe' not in seg['groups'] for seg in invalid['mcu_time']['segments'])
    assert str(INVALID_TIME) in (root / 'invalid/data/probe.csv').read_text()
    print('PASS O01 rates: continuous, sequence wrap and gaps, missing System quality, explicit break, repeated and unclosed gaps')


def dot_sample(source, target):
    destination = target / 'dot_capture'
    shutil.copytree(source, destination)
    analyze(destination)
    for name in ('raw.bin', 'schema.json', *[f'data/{p.name}' for p in (source / 'data').glob('*.csv')]):
        assert (source / name).read_bytes() == (destination / name).read_bytes(), name
    meta = json.loads((destination / 'metadata.json').read_text())
    timing = meta['mcu_time']
    assert timing['whole_capture_rate'] == 'unreliable'
    assert len(timing['breaks']) == 1 and len(timing['segments']) == 2
    assert meta['groups_observed']['system']['observed_hz'] is None
    assert timing['segments'][-1]['groups']['system']['timestamped_hz'] == 10
    print('PASS Dot原始采集: System全段频率不可计算，恢复后10 Hz，原始帧、schema和CSV逐字节一致')


def missing_marker(source, target):
    destination = target / 'dot_missing_marker'
    shutil.copytree(source, destination)
    analyze(destination)
    for name in ('raw.bin', 'schema.json', *[f'data/{p.name}' for p in (source / 'data').glob('*.csv')]):
        assert (source / name).read_bytes() == (destination / name).read_bytes(), name
    meta = json.loads((destination / 'metadata.json').read_text())
    timing = meta['mcu_time']
    assert timing['whole_capture_rate'] == 'continuity_unknown' and not timing['breaks']
    gap, = timing['uncertain_intervals']
    assert gap['missing_system_frames'] == meta['groups_observed']['system']['gaps'] == 2
    assert all(r['observed_hz'] is None and r['timestamped_hz'] is None
               for r in meta['groups_observed'].values())
    print('PASS Dot唯一System质量标记丢失: 连续性未知，跨段率为null，原始帧、schema和CSV逐字节一致')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dot-capture', type=Path)
    parser.add_argument('--dot-missing-marker', type=Path)
    parser.add_argument('--out', type=Path)
    args = parser.parse_args()
    with tempfile.TemporaryDirectory() as work:
        work = Path(work)
        synthetic(work)
        if args.dot_capture:
            dot_sample(args.dot_capture, args.out or work)
        if args.dot_missing_marker:
            missing_marker(args.dot_missing_marker, args.out or work)
