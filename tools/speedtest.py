#!/usr/bin/env python3
"""Throughput test against main/speedtest.c on the tanmatsu.

usage: speedtest.py HOST [D|U|B|R] [seconds] [udp_rate_mbit]
  D: TCP device -> PC (default)   U: TCP PC -> device
  B: UDP device -> PC             R: UDP PC -> device (sent at udp_rate_mbit, default 60)
"""
import socket
import struct
import sys
import time

host = sys.argv[1]
mode = sys.argv[2] if len(sys.argv) > 2 else "D"
secs = float(sys.argv[3]) if len(sys.argv) > 3 else 10.0
udp_rate = float(sys.argv[4]) if len(sys.argv) > 4 else 60.0

s = socket.create_connection((host, 5001), timeout=10)
samples = []
extra = ""
if mode == "D":
    s.sendall(b"D")
    buf = bytearray(256 * 1024)
    t0 = last = time.monotonic()
    total = acc = 0
    while True:
        n = s.recv_into(buf)
        if n == 0:
            break
        total += n
        acc += n
        now = time.monotonic()
        if now - last >= 1.0:
            samples.append(acc / (now - last))
            acc, last = 0, now
        if now - t0 >= secs:
            break
    dt = time.monotonic() - t0
    s.close()
    rate = total / dt
elif mode == "U":
    s.sendall(b"U")
    payload = bytes(64 * 1024)
    t0 = time.monotonic()
    while time.monotonic() - t0 < secs:
        s.sendall(payload)
    s.shutdown(socket.SHUT_WR)
    reply = s.recv(64).decode().split()
    s.close()
    total, ms = int(reply[0]), int(reply[1])
    rate = total / (ms / 1000.0)
elif mode == "B":
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    u.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
    u.bind(("", 0))
    u.settimeout(1.0)
    s.sendall(b"B" + struct.pack(">HI", u.getsockname()[1], int(secs * 1000)))
    got = pkts = 0
    seqs = set()
    t_first = t_last = None
    while True:
        try:
            d = u.recv(2048)
        except socket.timeout:
            break
        now = time.monotonic()
        if t_first is None:
            t_first = now
        else:
            got += len(d)
        t_last = now
        pkts += 1
        seqs.add(struct.unpack("<I", d[:4])[0])
    reply = s.recv(64).decode().split()
    s.close()
    sent_bytes, errs = int(reply[0]), int(reply[2])
    rate = got / (t_last - t_first) if t_first and t_last > t_first else 0
    sent_pkts = sent_bytes // 1472
    lost = sent_pkts - len(seqs)
    extra = f" (device sent {sent_bytes * 8 / secs / 1e6:.1f} Mbit/s, lost {lost}/{sent_pkts}, send errors {errs})"
elif mode == "R":
    s.sendall(b"R" + struct.pack(">HI", 5002, int(secs * 1000)))
    s.recv(1)  # 'G': device is listening
    u = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    payload = bytes(1472)
    interval = 1472 * 8 / (udp_rate * 1e6)
    t0 = time.monotonic()
    nxt = t0
    sent = 0
    while time.monotonic() - t0 < secs:
        u.sendto(payload, (host, 5002))
        sent += 1
        nxt += interval
        while time.monotonic() < nxt:
            pass
    reply = s.recv(64).decode().split()
    s.close()
    total, ms = int(reply[0]), int(reply[1])
    rate = total / (ms / 1000.0) if ms else 0
    extra = f" (offered {udp_rate:.0f} Mbit/s, delivered {total // 1472}/{sent} datagrams)"
lo = min(samples) / 1e6 if samples else 0
hi = max(samples) / 1e6 if samples else 0
print(f"{mode}: {rate / 1e6:.2f} MB/s = {rate * 8 / 1e6:.1f} Mbit/s"
      + (f" (1s min {lo:.2f} max {hi:.2f} MB/s)" if samples else "") + extra)
