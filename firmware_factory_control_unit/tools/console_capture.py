#!/usr/bin/env python3
"""Records the FCU's serial console (ST-LINK virtual COM port) with PC timestamps into a file, to find
out afterwards what happened when the board "disconnected": a new start banner ("=== FactoryInABox",
its "reset" line names the cause: brown-out, watchdog, software ...) means the MCU restarted; the
heartbeat lines going on (uptime keeps counting) mean only the network/USB connection dropped. The
heartbeat every 3 s also shows the bus voltage (INA226) before the event.

Passive: opens the port without touching DTR/RTS, sends nothing, no debugger access (the target is
neither reset nor halted).

  python tools/console_capture.py COM22                 # until Ctrl+C, file console-<time>.log
  python tools/console_capture.py COM22 --out run.log

Needs pyserial.
"""
import argparse
import datetime
import sys
import time

import serial

ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("port")
ap.add_argument("--baud", type=int, default=115200)
ap.add_argument("--out", help="default: console-YYYYmmdd-HHMMSS.log in the current directory")
args = ap.parse_args()
out = args.out or datetime.datetime.now().strftime("console-%Y%m%d-%H%M%S.log")

s = serial.Serial()
s.port, s.baudrate, s.timeout = args.port, args.baud, 0.5
s.dtr = False
s.rts = False
s.open()
print(f"recording {args.port} to {out} (Ctrl+C ends)")
buf = b""
last_data = time.monotonic()
with open(out, "a", encoding="utf-8") as f:
    try:
        while True:
            d = s.read(4096)
            now = datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]
            if d:
                last_data = time.monotonic()
                buf += d
                while b"\n" in buf:
                    line, buf = buf.split(b"\n", 1)
                    text = line.decode(errors="replace").rstrip("\r")
                    if not text.strip():
                        continue
                    entry = f"{now} {text}"
                    f.write(entry + "\n")
                    f.flush()
                    if "===" in text or " reset " in text or "WRN" in text or "ERR" in text:
                        print(entry)
            elif time.monotonic() - last_data > 10:
                entry = f"{now} [capture] no console output for 10 s (board off or halted?)"
                f.write(entry + "\n")
                f.flush()
                print(entry)
                last_data = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        s.close()
sys.exit(0)
