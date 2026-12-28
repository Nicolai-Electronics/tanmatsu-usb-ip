#!/usr/bin/env python3
"""Pending-interrupt-URB disconnect test for the tanmatsu USB/IP server.

Reproduces the classic CDC scenario: client submits an interrupt IN URB, the
device NAKs (no data), then the client disconnects. The server must notice
the dead socket, tear down the session, and still serve the next import.

Usage: python3 tools/test_pending_abort.py [board-ip]   (default 192.168.1.225)
"""
import socket
import struct
import sys
import time

IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.225"
PORT = 3240
BUSID = b"1-1"


def recvn(s, n):
    buf = b""
    while len(buf) < n:
        chunk = s.recv(n - len(buf))
        if not chunk:
            raise RuntimeError("connection closed (wanted %d bytes)" % n)
        buf += chunk
    return buf


def ctrl_xfer(s, seq, devid, setup, direction, buf_len):
    pdu = struct.pack(">IIIII", 1, seq, devid, direction, 0)
    pdu += struct.pack(">IIIII", 0, buf_len, 0, 0, 0) + setup
    s.sendall(pdu)
    rep = recvn(s, 48)
    status, actual = struct.unpack(">ii", rep[20:28])
    data = recvn(s, actual) if (status == 0 and actual > 0 and direction == 1) else b""
    return status, actual, data


def find_endpoints(s, devid):
    """Parse the config descriptor; return (bulk_in, intr_in) or (None, None)."""
    pdu = struct.pack(">IIIII", 1, 30, devid, 1, 0)
    # Config descriptor index is 0-based (config value 1 => wValue 0x0200);
    # index 1 STALLs on the PPK2.
    pdu += struct.pack(">IIIII", 0, 512, 0, 0, 0) + bytes([0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 0x00, 0x02])
    s.sendall(pdu)
    rep = recvn(s, 48)
    st, ac = struct.unpack(">ii", rep[20:28])
    if st != 0:
        return None, None
    cfg = recvn(s, ac)
    bulk_in = intr_in = None
    i = 0
    while i + 2 <= len(cfg):
        blen, btype = cfg[i], cfg[i + 1]
        if blen < 2:
            break
        if btype == 0x05 and blen >= 7:  # endpoint descriptors are 7 bytes
            ear, attr = cfg[i + 2], cfg[i + 3]
            kind = attr & 0x03
            if kind == 0x02 and (ear & 0x80) and bulk_in is None:
                bulk_in = ear
            elif kind == 0x03 and (ear & 0x80) and intr_in is None:
                intr_in = ear
        i += blen
    return bulk_in, intr_in


def main():
    # --- Phase 1: import, configure, submit interrupt IN, then hang up ---
    s = socket.create_connection((IP, PORT), timeout=10)
    # IMPORT and grab devnum from the echoed device descriptor
    s.sendall(struct.pack(">HHI", 0x0111, 0x8003, 0))
    s.sendall(BUSID.ljust(32, b"\0"))
    v, c, st = struct.unpack(">HHI", recvn(s, 8))
    assert st == 0, "import failed status=%d" % st
    udev = recvn(s, 312)
    busnum, devnum, speed = struct.unpack(">III", udev[288:300])
    devid = (busnum << 16) | devnum
    print("import ok (devid=%08x)" % devid)

    set_conf_on = bytes([0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])
    st, ac, _ = ctrl_xfer(s, 1, devid, set_conf_on, 0, 0)
    print("SET_CONFIGURATION(1): status=%d" % st)
    assert st == 0

    bulk_in_ep, intr_in_ep = find_endpoints(s, devid)
    print("discovered endpoints: bulk IN=%s intr IN=%s"
          % (hex(bulk_in_ep) if bulk_in_ep else "none",
             hex(intr_in_ep) if intr_in_ep else "none"))

    # Interrupt IN on the discovered endpoint: the device has no data, so the
    # URB pends indefinitely (normal). The server must keep it pending without
    # blocking other commands, then abort it via teardown when we hang up.
    if intr_in_ep is not None:
        pdu = struct.pack(">IIIII", 1, 15, devid, 1, intr_in_ep & 0x7F)
        pdu += struct.pack(">IIIII", 0, 10, 0, 0, 0) + b"\0" * 8  # buf_len=10
        s.sendall(pdu)
        print("interrupt IN submitted (seq 15, ep %02x); waiting 3 s..." % intr_in_ep)
        time.sleep(3)
    else:
        print("no interrupt IN endpoint found; skipping pending-URB phase")

    # Hang up abruptly, exactly like a client crash / cable pull.
    s.close()
    print("socket closed; server should abort pending URBs via teardown")
    time.sleep(3)

    # --- Phase 2: server must still be healthy ---
    s2 = socket.create_connection((IP, PORT), timeout=10)
    s2.sendall(struct.pack(">HHI", 0x0111, 0x8003, 0))
    s2.sendall(BUSID.ljust(32, b"\0"))
    v, c, st = struct.unpack(">HHI", recvn(s2, 8))
    if st != 0:
        print("FAIL: re-import after abort failed status=%d" % st)
        s2.close()
        return 1
    udev = recvn(s2, 312)
    busnum, devnum, speed = struct.unpack(">III", udev[288:300])
    devid2 = (busnum << 16) | devnum
    print("re-import ok (devid=%08x)" % devid2)

    get_desc = bytes([0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00])
    st, ac, d = ctrl_xfer(s2, 16, devid2, get_desc, 1, 18)
    print("GET_DESCRIPTOR after abort: status=%d actual=%d %s"
          % (st, ac, d[:8].hex() if d else ""))
    if st != 0 or ac != 18:
        print("FAIL: control transfer broken after abort")
        s2.close()
        return 1

    # Bulk IN sanity: an idle device may keep this pending (no data ready);
    # that is fine - just verify the session serves it or holds it cleanly.
    if bulk_in_ep is not None:
        s2.settimeout(5)
        pdu = struct.pack(">IIIII", 1, 17, devid2, 1, bulk_in_ep & 0x7F)
        pdu += struct.pack(">IIIII", 0, 64, 0, 0, 0) + b"\0" * 8
        s2.sendall(pdu)
        try:
            rep = recvn(s2, 48)
            status, actual = struct.unpack(">ii", rep[20:28])
            print("bulk IN after abort: status=%d actual=%d" % (status, actual))
        except socket.timeout:
            print("bulk IN after abort: still pending (no data ready; OK)")

    s2.close()
    print("pending-abort test passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())