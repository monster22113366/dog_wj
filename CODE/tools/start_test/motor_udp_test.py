#!/usr/bin/env python3
"""dog_wj 单电机 UDP V2 联调工具（仅用于 H3-Bench-UDP 台架固件）。

Python 3 标准库，无外部依赖。小电脑 ECM: 192.168.77.1/24。
MCU: 192.168.77.2:50000，主机接收端口: 50001。
运行前由 MCU 负责人确认台架安全、零位校准完成、网络控制权空闲。
Ctrl+C 请求 DISABLE；异常运动立即使用硬件断电开关。
不自动重启会话，不适用于正式十二轴整机。
"""
import csv
import math
import secrets
import signal
import socket
import struct
import time
from datetime import datetime
from pathlib import Path

# ===== 正式 UDP V2 协议（沿用 mcu_udp_v2.py 的格式） =====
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
    if kind != 1 or size != STATE.size:
        raise ValueError('invalid STATE type or payload length')
    stamp, age, ack, faults, joints, imu, mode, *rest = STATE.unpack_from(raw, HEADER.size)
    if mode >= len(MODES) or imu > 1 or joints & ~0xfff or faults & ~0x1ff or rest[30] > 2:
        raise ValueError('invalid STATE validity or mode')
    return dict(type='STATE', seq=seq, boot_id=boot, session_id=session,
                sample_time_us=stamp, max_sensor_age_us=age,
                ack_target_seq=ack, fault_bits=faults, joint_valid_mask=joints,
                imu_valid=imu, mcu_mode=mode, mode=MODES[mode],
                q_rad=rest[:12], dq_rad_s=rest[12:24],
                omega_body_rad_s=rest[24:27], gravity_body=rest[27:30],
                remote_mode=rest[30], vx_ref=rest[31])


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
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError('STATE timeout')
        sock.settimeout(remaining)
        data, source = sock.recvfrom(512)
        if source != (peer, PORT_MCU):
            continue
        try:
            return decode(data)
        except ValueError:
            continue


# ===== 联调参数：仅 FR_ROLL（第 0 轴） =====
HOST = '192.168.77.1'
PEER = '192.168.77.2'
PERIOD = 0.020             # TARGET 50 Hz
SPEED = 1.0                # 输出轴目标速度 rad/s
MAX_TRAVEL = 90.0          # 有限台架试验行程 rad
MASK = 0x001               # 仅第 0 轴反馈有效
ZERO = [0.0] * 12


class MotorTest:
    def __init__(self):
        self.session = secrets.randbelow(0xffffffff) + 1
        self.stop_requested = False
        self.rows = []
        self.latest = None
        self.last_rx = 0.0
        self.seq = 0
        self.boot = None
        self.started = False
        self.qref = 0.0
        self.request_mode = 0
        self.t0 = time.monotonic()
        self.stop_seq = None
        self.stop_ack = False

    def on_stop(self, signum, frame):
        self.stop_requested = True

    def receive_until(self, sock, deadline):
        while time.monotonic() < deadline:
            try:
                s = read_state(sock, PEER, deadline)
            except TimeoutError:
                break
            if self.boot is not None and s['boot_id'] != self.boot:
                raise RuntimeError('MCU rebooted')
            if self.latest is not None and s['boot_id'] == self.latest['boot_id']:
                delta = (s['seq'] - self.latest['seq']) & 0xffffffff
                if not 0 < delta < 0x80000000:
                    continue
            self.latest = s
            self.last_rx = time.monotonic()
            # 对每一帧记录终止 ACK，避免关闭会话后被后续 STATE 覆盖。
            if (self.stop_seq is not None and s['session_id'] == self.session
                    and s['ack_target_seq'] == self.stop_seq):
                self.stop_ack = True
            self.rows.append(dict(
                host_time_s=self.last_rx-self.t0,
                mcu_time_us=s['sample_time_us'], boot_id=s['boot_id'],
                state_seq=s['seq'], target_seq=self.seq, ack=s['ack_target_seq'],
                session=s['session_id'], request_mode=self.request_mode,
                mcu_mode=s['mcu_mode'], fault_bits=s['fault_bits'],
                valid_mask=s['joint_valid_mask'], imu_valid=s['imu_valid'],
                max_sensor_age_us=s['max_sensor_age_us'],
                q_ref_rad=self.qref, q_rad=s['q_rad'][0], dq_rad_s=s['dq_rad_s'][0]))

    def check_state(self):
        s = self.latest
        if s is None or time.monotonic()-self.last_rx > 0.030:
            raise RuntimeError('STATE missing or stale')
        if s['fault_bits']:
            raise RuntimeError(f"MCU fault: 0x{s['fault_bits']:x}")
        if s['joint_valid_mask'] != MASK:
            raise RuntimeError(f"Invalid joint mask: 0x{s['joint_valid_mask']:03x}")
        q, dq = s['q_rad'][0], s['dq_rad_s'][0]
        if not math.isfinite(q) or not math.isfinite(dq):
            raise RuntimeError('Invalid feedback')
        return q, dq

    def send_target(self, sock, mode, target):
        if self.stop_requested and mode != 0:
            raise InterruptedError('Stop requested')
        angles = ZERO.copy()
        angles[0] = target
        self.seq = (self.seq + 1) & 0xffffffff or 1
        self.qref = target
        self.request_mode = mode
        packet = encode_target(self.boot, self.session, self.seq,
                               self.latest['seq'] if mode in (1, 2) else 0,
                               mode, angles)
        if mode != 0:
            self.started = True
        else:
            self.stop_seq = self.seq
        sock.sendto(packet, (PEER, PORT_MCU))
        return packet

    def check_ack(self):
        if self.latest['session_id'] != self.session:
            raise RuntimeError('Session rejected or lost')
        if self.latest['ack_target_seq'] != self.seq:
            raise RuntimeError(f"ACK mismatch: sent={self.seq}, ack={self.latest['ack_target_seq']}")

    def check_schedule(self, deadline):
        if time.monotonic()-deadline > 0.008:
            raise RuntimeError('Host schedule overrun')

    def disable(self, sock):
        print('\nSending DISABLE...', flush=True)
        packet = self.send_target(sock, 0, 0.0)
        end = time.monotonic() + 1.5
        stationary_since = None
        retries = 0
        last_state_seq = None
        while time.monotonic() < end:
            self.receive_until(sock, min(end, time.monotonic()+PERIOD))
            s = self.latest
            stationary = (s is not None and time.monotonic()-self.last_rx < 0.030
                          and s['session_id'] in (0, self.session)
                          and s['mcu_mode'] == 0 and s['joint_valid_mask'] == MASK
                          and math.isfinite(s['dq_rad_s'][0]) and abs(s['dq_rad_s'][0]) <= 0.05)
            if stationary and s['seq'] != last_state_seq:
                if stationary_since is None:
                    stationary_since = self.last_rx
                if self.last_rx-stationary_since >= 0.1:
                    print('DISABLE ACK:', 'PASS' if self.stop_ack else 'NOT OBSERVED')
                    print('Disabled + stationary feedback: PASS', flush=True)
                    if not self.stop_ack:
                        print('Warning: stop cause is not confirmed by ACK.', flush=True)
                    return self.stop_ack
            elif not stationary:
                stationary_since = None
            if s is not None:
                last_state_seq = s['seq']
            if not self.stop_ack and retries < 3 and (s is None or s['session_id'] == self.session):
                sock.sendto(packet, (PEER, PORT_MCU))
                retries += 1
        raise RuntimeError('STOP not confirmed')

    def run(self, sock):
        self.receive_until(sock, time.monotonic()+0.3)
        q, dq = self.check_state()
        self.boot = self.latest['boot_id']
        if self.latest['session_id'] != 0 or self.latest['mcu_mode'] != 0:
            raise RuntimeError('MCU is not idle')
        if abs(q) > 0.01 or abs(dq) > 0.05:
            raise RuntimeError('Initial pose not ready; ask MCU operator to check calibration')
        print(f'Boot ID: {self.boot}\nSession: {self.session}\nSTATE precheck: PASS', flush=True)

        try:
            print('Entering STAND...', flush=True)
            start = deadline = time.monotonic()
            while not self.stop_requested:
                self.check_state()
                if self.seq:
                    self.check_ack()
                if time.monotonic()-start > 4.0:
                    raise RuntimeError('STAND timeout')
                self.send_target(sock, 1, 0.0)
                deadline += PERIOD
                self.receive_until(sock, deadline)
                self.check_state()
                self.check_ack()
                self.check_schedule(deadline)
                if self.latest['mcu_mode'] == 2:
                    break
                if self.latest['mcu_mode'] not in (0, 1):
                    raise RuntimeError('Unexpected STAND state')

            if self.stop_requested:
                return
            print('READY: PASS\nPOLICY running. Ctrl+C to stop.', flush=True)
            q0, _ = self.check_state()
            start = deadline = last_print = time.monotonic()
            first_policy = True
            while not self.stop_requested:
                now = time.monotonic()
                q, dq = self.check_state()
                self.check_ack()
                if not first_policy and self.latest['mcu_mode'] != 3:
                    raise RuntimeError('POLICY state lost')
                travel = SPEED*(now-start)
                target = q0+travel
                if abs(travel) >= MAX_TRAVEL or abs(target) >= MAX_TRAVEL:
                    print('Maximum test travel reached', flush=True)
                    break
                if abs(q) >= MAX_TRAVEL or abs(dq) > 5.0 or abs(target-q) > 0.3:
                    raise RuntimeError('Motion boundary exceeded')
                self.send_target(sock, 2, target)
                first_policy = False
                deadline += PERIOD
                self.receive_until(sock, deadline)
                q, dq = self.check_state()
                self.check_ack()
                if time.monotonic()-last_print >= 0.5:
                    print(f'q={q:8.3f} rad | dq={dq:7.3f} rad/s | '
                          f'turns={(q-q0)/(2*math.pi):7.3f} | '
                          f"ACK={self.latest['ack_target_seq']}", flush=True)
                    last_print = time.monotonic()
                self.check_schedule(deadline)
        except InterruptedError:
            if not self.stop_requested:
                raise
        finally:
            if self.started:
                try:
                    if not self.disable(sock):
                        raise RuntimeError('Stationary feedback observed, DISABLE ACK unconfirmed; investigate logs')
                except BaseException:
                    print('STOP verification incomplete. CUT MOTOR POWER if not already safely stopped.', flush=True)
                    raise


def main():
    test = MotorTest()
    signal.signal(signal.SIGINT, test.on_stop)
    signal.signal(signal.SIGTERM, test.on_stop)
    print('dog_wj 单电机 UDP V2 联调（H3-Bench-UDP）')
    print(f'Host {HOST}:{PORT_HOST} -> MCU {PEER}:{PORT_MCU}')
    print(f'Target: {SPEED} rad/s, 50 Hz; maximum travel: {MAX_TRAVEL} rad')
    print('确认电机固定、轴端隔离、限流、硬件断电开关有效，MCU 已完成零位校准。')
    if input('确认后输入 YES 开始: ').strip() != 'YES' or test.stop_requested:
        print('Cancelled')
        return 0
    output = Path.cwd() / f'H3_udp_speed_{datetime.now():%Y%m%d_%H%M%S_%f}.csv'
    status = 0
    try:
        # 先确认日志文件可以创建，再尝试控制。
        with output.open('x', newline='', encoding='utf-8') as f:
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                    sock.bind((HOST, PORT_HOST))
                    test.run(sock)
            except (OSError, ValueError, RuntimeError) as exc:
                print(f'Test ended: {exc}', flush=True)
                status = 1
            finally:
                if test.rows:
                    writer = csv.DictWriter(f, fieldnames=list(test.rows[0]))
                    writer.writeheader()
                    writer.writerows(test.rows)
                print('STATE samples:', len(test.rows))
                print('CSV:', output)
    except OSError as exc:
        print(f'File/log error: {exc}')
        status = 1
    return status


if __name__ == '__main__':
    raise SystemExit(main())
