#!/usr/bin/env python3
"""Run the bounded ROS inspection test while recording CAN traffic classes."""
from datetime import datetime
import json
from pathlib import Path
import select
import socket
import struct
import subprocess
import threading
import time
from zoneinfo import ZoneInfo

from configure_can import identify


def main():
    root = Path(__file__).resolve().parent
    trace = {p['interface']: {'ids': {}, 'refresh_requests': 0, 'unexpected': []}
             for p in identify()}
    sockets, errors = {}, []
    stop = threading.Event()
    for name in trace:
        sock = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 * 1024 * 1024)
        sock.bind((name,))
        sock.setblocking(False)
        sockets[sock] = name

    def listen():
        try:
            while not stop.is_set():
                ready, _, _ = select.select(list(sockets), [], [], .05)
                for sock in ready:
                    frame = sock.recv(72)
                    can_id, length = struct.unpack_from('=IB', frame)
                    data = frame[8:8 + length]
                    entry, key = trace[sockets[sock]], hex(can_id)
                    entry['ids'][key] = entry['ids'].get(key, 0) + 1
                    if (can_id == 0x7ff and length == 8 and 1 <= data[0] <= 8
                            and data[1:] == bytes([0, 0xcc, 0, 0, 0, 0, 0])):
                        entry['refresh_requests'] += 1
                    elif not (0x11 <= can_id <= 0x18 and length == 8):
                        if len(entry['unexpected']) < 30:
                            entry['unexpected'].append({'id': key, 'payload': data.hex()})
        except Exception as exc:
            errors.append(str(exc))

    thread = threading.Thread(target=listen)
    thread.start()
    try:
        result = subprocess.run(
            ['bash', '-c', 'source /opt/ros/jazzy/setup.bash && python3 verify_ros.py inspect'],
            cwd=root, capture_output=True, text=True, timeout=100)
        time.sleep(.1)
    finally:
        stop.set()
        thread.join()
        for sock in sockets:
            sock.close()
    ok = (result.returncode == 0 and not errors
          and all(e['refresh_requests'] > 0 and not e['unexpected'] for e in trace.values()))
    report = {'time': datetime.now(ZoneInfo('Asia/Shanghai')).isoformat(), 'ok': ok,
              'returncode': result.returncode, 'bus_capture': trace, 'capture_errors': errors,
              'stdout': result.stdout, 'stderr': result.stderr}
    (root / 'log/inspect_bus_audit.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
    print(json.dumps(report, ensure_ascii=False))
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
