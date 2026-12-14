#!/usr/bin/python3
"""Check the station PC clock before the Web controller starts its ROS modules."""
import argparse
from datetime import datetime, timezone
import ipaddress
import socket
import struct
import subprocess
import sys
import time
import uuid


def read_exact(sock, size, deadline):
    data = bytearray()
    while len(data) < size:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("PC clock query timed out")
        sock.settimeout(remaining)
        part = sock.recv(size - len(data))
        if not part:
            raise OSError("PC closed the clock connection")
        data.extend(part)
    return data


def pc_epoch(host):
    # SMB2 NEGOTIATE publishes UTC SystemTime before login or any share access.
    dialect = 0x0210
    header = struct.pack("<4sHHIHHIIQIIQ16s", b"\xfeSMB", 64, 0, 0, 0, 1,
                         0, 0, 0, 0, 0, 0, bytes(16))
    request = header + struct.pack("<HHHHI16sIHHH", 36, 1, 1, 0, 0,
                                   uuid.uuid4().bytes_le, 0, 0, 0, dialect)
    deadline = time.monotonic() + 2
    with socket.create_connection((host, 445), timeout=2) as sock:
        sock.sendall(len(request).to_bytes(4, "big") + request)
        length = int.from_bytes(read_exact(sock, 4, deadline), "big")
        if not 128 <= length <= 65535:
            raise ValueError("invalid SMB2 response length")
        response = read_exact(sock, length, deadline)
    protocol, header_size, _, status, command, _, flags, _, message_id = (
        struct.unpack_from("<4sHHIHHIIQ", response))
    body_size, _, selected_dialect = struct.unpack_from("<HHH", response, 64)
    if (protocol != b"\xfeSMB" or header_size != 64 or status or command or
            not flags & 1 or message_id != 0 or body_size != 65 or selected_dialect != dialect):
        raise ValueError("invalid SMB2 negotiate response")
    filetime, = struct.unpack_from("<Q", response, 104)
    epoch = filetime / 10_000_000 - 11_644_473_600
    if not 1_700_000_000 <= epoch <= 4_102_444_800:
        raise ValueError("PC time outside the board clock's accepted range")
    return epoch


def check_clock(host, read_only, manual=False):
    # Wi-Fi may acquire its route after network-online.target.
    deadline = time.monotonic() + (0 if read_only or manual else 20)
    while True:
        try:
            epoch = pc_epoch(host)
            break
        except OSError:
            if time.monotonic() >= deadline:
                raise
            time.sleep(1)
    offset = epoch - time.time()
    utc = datetime.fromtimestamp(epoch, timezone.utc).isoformat(timespec="milliseconds")
    print(f"station PC {host} UTC={utc} clock offset={offset:+.3f}s", flush=True)
    if read_only or (not manual and abs(offset) <= 2):
        return 0
    # The existing root-owned helper rechecks *all* ROS units just before setting
    # CLOCK_REALTIME, refuses a running module, and persists a successful step to RTC.
    result = subprocess.run(["/usr/bin/sudo", "-n", "/usr/local/sbin/s100-web-set-time"],
                            input=f"{round(epoch)}\n", text=True, timeout=8)
    if result.returncode == 3:
        print("ROS modules already running; clock adjustment deferred to next cold start")
        return 3
    elif result.returncode == 5:
        print("RTC update failed", file=sys.stderr)
        return 5
    elif result.returncode != 0:
        raise RuntimeError(f"clock/RTC helper failed (exit {result.returncode})")
    else:
        print("station PC clock applied before ROS startup; RTC updated")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("host", type=ipaddress.IPv4Address, help="station PC on the equipment LAN")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--check", action="store_true", help="read and compare clocks only")
    mode.add_argument("--manual", action="store_true", help="sync and persist RTC on operator request")
    args = parser.parse_args()
    try:
        sys.exit(check_clock(str(args.host), args.check, args.manual))
    except (OSError, RuntimeError, ValueError, subprocess.TimeoutExpired, struct.error) as error:
        print(f"station PC clock unavailable: {error}", file=sys.stderr)
        sys.exit(1)
