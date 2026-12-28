#!/usr/bin/env python3
"""Read log output from the Tanmatsu USB-Serial-JTAG console (/dev/ttyACM0).

Usage:
  python3 tools/mon.py            # stream forever
  python3 tools/mon.py 5          # stream for 5 seconds
  python3 tools/mon.py -r         # reset the board first, then stream for 10s
"""
import sys
import time

import serial


def main() -> None:
    args = sys.argv[1:]
    reset = "-r" in args
    args = [a for a in args if a != "-r"]
    duration = float(args[0]) if args else None

    port = serial.Serial("/dev/ttyACM0", 115200, timeout=0.1)
    if reset:
        # Pulse reset via DTR/RTS the way esptool does, then let it boot.
        port.setDTR(False)
        port.setRTS(True)
        time.sleep(0.1)
        port.setRTS(False)
        time.sleep(0.1)
        port.reset_input_buffer()
        duration = duration if duration is not None else 10.0

    start = time.time()
    try:
        while duration is None or time.time() - start < duration:
            data = port.read(4096)
            if data:
                sys.stdout.write(data.decode("utf-8", "replace"))
                sys.stdout.flush()
    except KeyboardInterrupt:
        pass
    finally:
        port.close()


if __name__ == "__main__":
    main()