#!/usr/bin/env python3
"""Passively inspect fresh Damiao motor status frames; never transmit CAN."""
import select
import socket
import struct
import sys
import time


def read_status(interfaces=('can1', 'can2'), timeout=2.0):
    sockets = {}
    result = {name: {} for name in interfaces}
    try:
        for name in interfaces:
            sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            sock.bind((name,))
            sock.setblocking(False)
            sockets[sock] = name
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and any(len(v) < 8 for v in result.values()):
            ready, _, _ = select.select(list(sockets), [], [], max(0, deadline - time.monotonic()))
            for sock in ready:
                data = sock.recv(72)
                if len(data) < 16:
                    continue
                can_id, length = struct.unpack_from('=IB', data)
                if can_id & 0xe0000000 or length < 1:
                    continue
                mid = can_id & 0x1fffffff
                if 0x11 <= mid <= 0x18 and (data[8] & 0x0f) == mid - 0x10:
                    result[sockets[sock]][mid] = data[8] >> 4
        return result
    finally:
        for sock in sockets:
            sock.close()


def require_enabled():
    statuses = read_status()
    failures = []
    for iface, motors in statuses.items():
        for mid in range(0x11, 0x19):
            code = motors.get(mid)
            if code != 1:
                detail = '无新反馈' if code is None else ('未使能' if code == 0 else f'状态/故障码 0x{code:X}')
                failures.append(f'{iface} 电机 {mid-0x10}: {detail}')
    if failures:
        raise RuntimeError('电机状态检查未通过：' + '；'.join(failures))
    return statuses


if __name__ == '__main__':
    try:
        if sys.argv[1:] == ['--all-disabled']:
            status = read_status()
            if not all(len(motors) == 8 and all(code == 0 for code in motors.values())
                       for motors in status.values()):
                raise SystemExit(1)
            print('左右臂 16 个电机均有新反馈且报告未使能。')
        elif sys.argv[1:]:
            raise SystemExit('不支持的参数')
        else:
            require_enabled()
            print('左右臂 16 个电机均有新反馈且报告已使能。')
    except (OSError, RuntimeError) as exc:
        print(exc)
        raise SystemExit(1)
