#!/usr/bin/env python3
"""Inspect or construct dog_wj UDP V2 datagrams using the Python standard library."""

import argparse
import json
import math
import socket
import struct
import time

MAGIC = b'SMC1'
VERSION = 2
PORT_MCU = 50000
PORT_HOST = 50001
HEADER = struct.Struct('<4sBBHIII')
STATE = struct.Struct('<QIIIHBB12f12f3f3fBf')
TARGET = struct.Struct('<IB3x12f')
MODES = ('disabled', 'rising', 'ready', 'policy', 'stopping', 'fault')


def decode(raw):
    if len(raw) < HEADER.size:
        raise ValueError('incomplete header')
    magic, ver, kind, size, seq, boot, session = HEADER.unpack_from(raw)
    if magic != MAGIC or ver != VERSION or not seq or not boot or len(raw) != HEADER.size + size:
        raise ValueError('invalid signature, version, sequence, boot ID or length')
    identity = dict(seq=seq, boot_id=boot, session_id=session)
    if kind == 1 and size == STATE.size:
        stamp, age, ack, faults, joints, imu, mode, *rest = STATE.unpack_from(raw, 20)
        if mode >= len(MODES) or imu > 1 or joints & ~0xfff or faults & ~0x1ff or rest[30] > 2:
            raise ValueError('invalid STATE validity or mode')
        return dict(type='STATE', **identity, sample_time_us=stamp, max_sensor_age_us=age,
                    ack_target_seq=ack, fault_bits=faults, joint_valid_mask=joints, imu_valid=imu,
                    mcu_mode=mode, mode=MODES[mode], q_rad=rest[:12], dq_rad_s=rest[12:24],
                    omega_body_rad_s=rest[24:27], gravity_body=rest[27:30],
                    remote_mode=rest[30], vx_ref=rest[31])
    if kind == 2 and size == TARGET.size:
        ref, mode, *angles = TARGET.unpack_from(raw, 20)
        if raw[25:28] != bytes(3):
            raise ValueError('nonzero reserved bytes')
        encode_target(boot, session, seq, ref, mode, angles)
        return dict(type='TARGET', **identity, state_seq_used=ref, mode_request=mode, q_ref_rad=angles)
    raise ValueError('invalid type or payload length')


def encode_target(boot, session, seq, ref, mode, angles):
    if not all(0 < value <= 0xffffffff for value in (boot, session, seq)):
        raise ValueError('boot, session and sequence must be nonzero uint32')
    if not 0 <= mode <= 3 or not 0 <= ref <= 0xffffffff:
        raise ValueError('invalid mode or reference')
    active = mode in (1, 2)
    if active and not ref:
        raise ValueError('active mode requires a STATE reference')
    if len(angles) != 12 or any(not math.isfinite(x) or (not active and x != 0) for x in angles):
        raise ValueError('expected twelve finite angles; stop and crouch use zeros')
    try:
        body = TARGET.pack(ref, mode, *angles)
    except (OverflowError, struct.error) as exc:
        raise ValueError('angle outside float32 representation') from exc
    return HEADER.pack(MAGIC, VERSION, 2, len(body), seq, boot, session) + body


def read_state(sock, peer, deadline):
    while True:
        sock.settimeout(max(0.001, deadline - time.monotonic()))
        if time.monotonic() >= deadline:
            raise TimeoutError('STATE timeout')
        data, source = sock.recvfrom(512)
        if source != (peer, PORT_MCU):
            continue
        try:
            state = decode(data)
        except ValueError:
            continue
        if state['type'] == 'STATE':
            return state


def main():
    def integer(value):
        return int(value, 0)

    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    decoder = sub.add_parser('decode', help='decode a hex datagram offline')
    decoder.add_argument('hex')
    encoder = sub.add_parser('encode', help='make a TARGET hex datagram offline')
    for name in ('boot', 'session', 'seq', 'ref', 'mode'):
        encoder.add_argument(name, type=integer)
    encoder.add_argument('angles', nargs='*', type=float)
    for name in ('listen', 'disable'):
        receiver = sub.add_parser(name, help='listen for STATE' if name == 'listen' else 'request Mode 0 in the current session')
        receiver.add_argument('--bind', default='192.168.77.1')
        receiver.add_argument('--peer', default='192.168.77.2')
        receiver.add_argument('--timeout', type=float, default=2.0)
        if name == 'listen':
            receiver.add_argument('--count', type=int, default=1)
        else:
            receiver.add_argument('--session', type=integer, required=True)
    args = parser.parse_args()
    try:
        if args.command == 'decode':
            print(json.dumps(decode(bytes.fromhex(args.hex)), ensure_ascii=False))
        elif args.command == 'encode':
            print(encode_target(args.boot, args.session, args.seq, args.ref,
                                args.mode, args.angles or [0.0] * 12).hex(' '))
        else:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind((args.bind, PORT_HOST))
                deadline = time.monotonic() + args.timeout
                if args.command == 'listen':
                    for _ in range(args.count):
                        print(json.dumps(read_state(sock, args.peer, deadline)))
                else:
                    state = read_state(sock, args.peer, deadline)
                    if not args.session or state['session_id'] != args.session:
                        raise ValueError('session does not match the current firmware STATE')
                    seq = ((state['ack_target_seq'] + 1) & 0xffffffff) or 1
                    sock.sendto(encode_target(state['boot_id'], args.session, seq, 0, 0, [0.0] * 12),
                                (args.peer, PORT_MCU))
                    while True:
                        state = read_state(sock, args.peer, deadline)
                        if state['session_id'] == args.session and state['ack_target_seq'] == seq:
                            print(json.dumps(state))
                            break
    except (OSError, ValueError) as exc:
        parser.exit(1, f'{exc}\n')


if __name__ == '__main__':
    main()
