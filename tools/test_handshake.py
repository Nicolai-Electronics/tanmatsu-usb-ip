#!/usr/bin/env python3
"""Root-free USB/IP handshake test for the tanmatsu server.

Speaks the USB/IP v1.1.1 wire protocol directly over TCP (no vhci-hcd, no
root needed): DEVLIST followed by IMPORT, then disconnect. Verifies the
handshake replies and prints the advertised device descriptor.

Usage: python3 tools/test_handshake.py [board-ip]   (default 192.168.1.225)
"""
import socket
import struct
import sys

IP = sys.argv[1] if len(sys.argv) > 1 else "192.168.1.225"
PORT = 3240


def recvn(s, n):
    buf = b""
    while len(buf) < n:
        chunk = s.recv(n - len(buf))
        if not chunk:
            raise RuntimeError("connection closed (wanted %d bytes)" % n)
        buf += chunk
    return buf


def op_common(s):
    v, c, st = struct.unpack(">HHI", recvn(s, 8))
    return v, c, st


def main():
    # --- DEVLIST ---
    s = socket.create_connection((IP, PORT), timeout=10)
    s.sendall(struct.pack(">HHI", 0x0111, 0x8005, 0))  # OP_REQ_DEVLIST
    v, c, st = op_common(s)
    print("DEVLIST reply: version=0x%04x code=0x%04x status=%d" % (v, c, st))
    assert c == 0x0005, "unexpected reply code"
    ndev = struct.unpack(">I", recvn(s, 4))[0]
    print("devices advertised:", ndev)
    if ndev:
        udev = recvn(s, 312)
        path = udev[0:256].split(b"\0")[0].decode(errors="replace")
        busid = udev[256:288].split(b"\0")[0].decode(errors="replace")
        busnum, devnum, speed = struct.unpack(">III", udev[288:300])
        vid, pid, bcd = struct.unpack(">HHH", udev[300:306])
        cls, sub, proto, cfgval, ncfg, nintf = struct.unpack("BBBBBB", udev[306:312])
        print("  busid=%r path=%r bus=%d dev=%d speed=%d" % (busid, path, busnum, devnum, speed))
        print("  %04x:%04x bcd=%04x class=%02x/%02x/%02x cfg=%d ncfg=%d nintf=%d"
              % (vid, pid, bcd, cls, sub, proto, cfgval, ncfg, nintf))
        for i in range(nintf):
            rec = recvn(s, 4)
            print("  interface[%d]: class=%02x/%02x/%02x" % (i, rec[0], rec[1], rec[2]))
    s.close()

    if ndev == 0:
        print("No device to import - plug one into the board's USB-A port.")
        return 1

    # --- IMPORT ---
    s = socket.create_connection((IP, PORT), timeout=10)
    s.sendall(struct.pack(">HHI", 0x0111, 0x8003, 0))  # OP_REQ_IMPORT
    s.sendall(busid.encode().ljust(32, b"\0"))
    v, c, st = op_common(s)
    print("IMPORT reply: version=0x%04x code=0x%04x status=%d" % (v, c, st))
    if st == 0:
        udev = recvn(s, 312)
        echo_busid = udev[256:288].split(b"\0")[0].decode(errors="replace")
        print("import OK, udev busid echo: %r" % echo_busid)
        # --- URB tests: probe the control-transfer STALL pattern ---
        def ctrl_xfer(seq, setup, direction, buf_len, payload=None):
            pdu = struct.pack(">IIIII", 1, seq, (1 << 16) | devnum, direction, 0)
            pdu += struct.pack(">IIIII", 0, buf_len, 0, 0, 0) + setup
            if payload:
                pdu += payload
            s.sendall(pdu)
            rep = recvn(s, 48)
            cmd, sq, devid, dirn, ep = struct.unpack(">IIIII", rep[0:20])
            status, actual, sf, nop, err = struct.unpack(">iiiii", rep[20:40])
            data = recvn(s, actual) if (status == 0 and actual > 0 and direction == 1) else b""
            print("seq=%d dir=%s buf=%d -> status=%d actual=%d %s"
                  % (sq, "IN " if direction else "OUT", buf_len, status, actual,
                     data[:8].hex() if data else ""))
            return status, actual, data

        get_desc = bytes([0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00])
        get_desc_8 = bytes([0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x08, 0x00])
        set_conf_off = bytes([0x00, 0x09, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00])
        set_conf_on = bytes([0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00])
        st7, ac7, d7 = ctrl_xfer(7, get_desc, 1, 18)    # GET_DESCRIPTOR device, 18B (baseline)
        st8, ac8, d8 = ctrl_xfer(8, get_desc_8, 1, 8)   # GET_DESCRIPTOR device, 8B (single packet)
        st9, ac9, _ = ctrl_xfer(9, set_conf_off, 0, 0)  # SET_CONFIGURATION(0): unconfigure
        st10, ac10, d10 = ctrl_xfer(10, get_desc, 1, 18)  # GET_DESCRIPTOR while unconfigured
        st11, ac11, _ = ctrl_xfer(11, set_conf_on, 0, 0)  # SET_CONFIGURATION(1): reconfigure
        st12, ac12, d12 = ctrl_xfer(12, get_desc, 1, 18)  # GET_DESCRIPTOR while configured
        for name, st, ac, d in [("18B-IN(configured)", st7, ac7, d7),
                                ("8B-IN(configured)", st8, ac8, d8),
                                ("SETCONF(0)-OUT", st9, ac9, b""),
                                ("18B-IN(unconfigured)", st10, ac10, d10),
                                ("SETCONF(1)-OUT", st11, ac11, b""),
                                ("18B-IN(configured)", st12, ac12, d12)]:
            print("  %-22s -> status=%d actual=%d %s" % (name, st, ac, d[:4].hex() if d else ""))
        good = d12 if (st12 == 0 and ac12 == 18) else (d10 if (st10 == 0 and ac10 == 18) else None)
        if good:
            b_length, b_type = good[0], good[1]
            vid, pid = struct.unpack("<HH", good[8:12])
            print("descriptor: len=%d type=%d vid=%04x pid=%04x" % (b_length, b_type, vid, pid))

        # --- Data endpoint tests (device-agnostic) ---
        # The old hardcoded 0x02/0x82 were BusPirate-only; discover the real
        # endpoints from the full configuration descriptor instead.
        s.settimeout(45)

        def find_endpoints():
            # Config descriptor index is 0-based: config value 1 => wValue 0x0200
            # (same convention as esp-usb enumeration and the Linux kernel).
            # Index 1 STALLs on the PPK2 -- only one configuration exists.
            setup = bytes([0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 0x00, 0x02])  # GET_DESCRIPTOR(config idx 0), 512B
            st, ac, cfg = ctrl_xfer(20, setup, 1, 512)
            if st == 0 and ac >= 4:
                total = struct.unpack("<H", cfg[2:4])[0]
                if total > len(cfg):
                    setup2 = bytes([0x80, 0x06, 0x00, 0x02, 0x00, 0x00]) + struct.pack("<H", total)
                    st, ac, cfg = ctrl_xfer(21, setup2, 1, total)
            bulk_out = bulk_in = intr_in = None
            if st == 0:
                i = 0
                while i + 2 <= len(cfg):
                    blen, btype = cfg[i], cfg[i + 1]
                    if blen < 2:
                        break
                    if btype == 0x05 and blen >= 7:  # endpoint descriptor (7 bytes)
                        ear, attr = cfg[i + 2], cfg[i + 3]
                        kind = attr & 0x03
                        if kind == 0x02:  # bulk
                            if (ear & 0x80) and bulk_in is None:
                                bulk_in = ear
                            elif not (ear & 0x80) and bulk_out is None:
                                bulk_out = ear
                        elif kind == 0x03 and (ear & 0x80) and intr_in is None:
                            intr_in = ear  # interrupt IN (e.g. CDC notification)
                    i += blen
            return bulk_out, bulk_in, intr_in

        bulk_out_ep, bulk_in_ep, intr_in_ep = find_endpoints()
        fmt = lambda e: hex(e) if e is not None else "none"
        print("discovered endpoints: bulk OUT=%s bulk IN=%s intr IN=%s"
              % (fmt(bulk_out_ep), fmt(bulk_in_ep), fmt(intr_in_ep)))

        def data_xfer(seq, ep, direction, buf_len, payload=None):
            pdu = struct.pack(">IIIII", 1, seq, (1 << 16) | devnum, direction, ep)
            pdu += struct.pack(">IIIII", 0, buf_len, 0, 0, 0) + b"\0" * 8
            if payload:
                pdu += payload
            s.sendall(pdu)
            rep = recvn(s, 48)
            status, actual = struct.unpack(">ii", rep[20:28])
            data = recvn(s, actual) if (status == 0 and actual > 0 and direction == 1) else b""
            print("  data seq=%d ep=%02x dir=%s len=%d -> status=%d actual=%d %s"
                  % (seq, ep, "IN " if direction else "OUT", buf_len, status, actual,
                     data[:8].hex() if data else ""))
            return status, actual, data

        if bulk_out_ep is not None:
            s.settimeout(10)
            try:
                st_bo, ac_bo, _ = data_xfer(13, bulk_out_ep & 0x7F, 0, 64, payload=b"\xAB" * 64)
                if st_bo == 0 and ac_bo == 64:
                    print("bulk OUT ok (device accepted 64 bytes)")
                else:
                    print("bulk OUT: status=%d (device may NAK)" % st_bo)
            except socket.timeout:
                print("bulk OUT still pending after 10 s (device not draining; OK)")
            s.settimeout(45)

        # Bulk IN: an idle device keeps this pending forever - that is normal
        # (the kernel always has a read URB queued). The server must NOT kill
        # it, and other URBs must keep flowing while it pends.
        pending_in = False
        if bulk_in_ep is not None:
            s.settimeout(3)
            pdu = struct.pack(">IIIII", 1, 14, (1 << 16) | devnum, 1, bulk_in_ep & 0x7F)
            pdu += struct.pack(">IIIII", 0, 64, 0, 0, 0) + b"\0" * 8
            s.sendall(pdu)
            try:
                rep = recvn(s, 48)
                status, actual = struct.unpack(">ii", rep[20:28])
                data = recvn(s, actual) if (status == 0 and actual > 0) else b""
                print("  bulk IN completed: status=%d actual=%d %s"
                      % (status, actual, data[:8].hex() if data else ""))
            except socket.timeout:
                pending_in = True
                print("  bulk IN still pending after 3 s (normal for an idle read)")
            s.settimeout(45)

        if pending_in:
            # Regression check for the async bridge: a control transfer must
            # complete while the bulk IN URB is still pending (the old
            # synchronous server deadlocked here for minutes).
            st15, ac15, _ = ctrl_xfer(15, get_desc, 1, 18)
            print("  control while bulk IN pending: status=%d actual=%d" % (st15, ac15))
            if st15 != 0 or ac15 != 18:
                print("FAIL: control transfer starved by a pending URB")
                s.close()
                return 1
            # Unlink the pending URB: the server acks immediately; the URB
            # itself is aborted by the session teardown when we hang up.
            # Full 48-byte PDU: 20-byte basic header + target seqnum + 24
            # bytes padding (all URB PDUs share one fixed size per the
            # kernel's usbip_protocol docs).
            s.sendall(struct.pack(">IIIII", 2, 16, 0, 0, 0)
                      + struct.pack(">i", 14) + b"\0" * 24)
            rep = recvn(s, 48)
            cmd, sq = struct.unpack(">II", rep[0:8])
            print("  UNLINK ack: cmd=%d seq=%d" % (cmd, sq))
            if cmd != 4 or sq != 16:
                print("FAIL: unexpected unlink ack")
                s.close()
                return 1

        # Hold the import briefly so board-side logs show the session, then
        # disconnect; the server should release the device.
        import time
        time.sleep(2)
    s.close()
    print("handshake test passed")
    return 0


if __name__ == "__main__":
    sys.exit(main())