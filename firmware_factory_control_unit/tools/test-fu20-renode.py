#!/usr/bin/env python3
"""FU-20 Lehrumrichter (docs/fu20.md), end to end in Renode on the TAP adapter (rto5s/emulation/renode/
setup-tap.ps1): over the WebSocket like the web page, registers written and read in pages.

  start       VfdConveyorEnable = 1, P1040 = 20 Hz (MOP), EIN am Bedienfeld: after the ramp the drive runs at
              20 Hz and the conveyor's duty (ConveyorPwm) is about 400 per mille (20 of 50 Hz, slip)
  stop        AUS1: frequency and duty go back to 0
  reset       the parameters are still there (flash, NVS key vfd_conveyor.params)

  cmake --build --preset rev3 && python tools/test-fu20-renode.py [--revision 1]

Run it unsandboxed (TAP). Exit code 0 = pass.
"""
import argparse
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--revision", type=int, choices=[1, 3], default=3)
ap.add_argument("--elf", type=Path)
ap.add_argument("--renode", default="C:/opt/renode/renode.exe")
args = ap.parse_args()
sys.path.insert(0, str(ROOT / "rto5s/emulation"))
import fcu_auth as fa  # noqa: E402
import fcu_identity  # noqa: E402
import net_test  # noqa: E402

elf = args.elf or ROOT / f"build/rev{args.revision}/firmware_factory_control_unit.elf"
resc = "fcu_rev3-net.resc" if args.revision == 3 else "fcu-net.resc"
uid_at = 0x1FF1E800 if args.revision == 3 else 0x08FFF800
ids, ids_path = fcu_identity.device_ids(elf)
fa.use_device_ids(ids_path)

with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
cmds = "; ".join([
    f"$bin=@{elf.as_posix()}",
    f"include @{(ROOT / 'rto5s/emulation/renode' / resc).as_posix()}",
    *[f"sysbus WriteDoubleWord {uid_at + 4 * i:#x} {w:#x}" for i, w in enumerate(fcu_identity.chip_words(ids))],
    f'emulation CreateServerSocketTerminal {port} "console" false',
    "connector Connect sysbus.usart3 console",
    "start",
])
stop = threading.Event()
net_test.start_servers(stop, [], [])
proc = subprocess.Popen([args.renode, "--disable-gui", "--plain", "--port", "-1", "-e", cmds],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
log: list[str] = []
failures = 0


def console() -> None:
    end = time.monotonic() + 60
    while time.monotonic() < end:
        try:
            con = socket.create_connection(("127.0.0.1", port))
            break
        except OSError:
            time.sleep(0.2)
    else:
        return
    try:
        for line in con.makefile("r", encoding="utf-8", errors="replace"):
            log.append(line.rstrip())
    except OSError:
        pass  # Renode ended


threading.Thread(target=console, daemon=True).start()


def check(name: str, ok: bool, detail: object = "") -> bool:
    global failures
    print(f"  [{'ok' if ok else 'FAIL'}] {name}{'' if ok else f': {detail}'}", flush=True)
    failures += not ok
    return ok


def wait_log(text: str, seconds: float, times: int = 1) -> bool:
    end = time.monotonic() + seconds
    while sum(text in line for line in log) < times:
        if time.monotonic() > end:
            return False
        time.sleep(0.2)
    return True


MODBUS, GET_REGISTERS, WRITE_HOLDING = 4, 1, 3  # schema/best_binary_buffers/ids.txt
CONVEYOR_PWM = 40                                 # generated/register_map.hpp
VFD_CONVEYOR_ENABLE, VFD_CONVEYOR_BOP_CMD, P1040 = 300, 303, 328  # holding
P1120 = 339                                       # Hochlaufzeit, 0,01 s
R0021, ZSW1 = 308, 300                            # input: Istfrequenz 0,01 Hz, Zustandswort
ws = None
corr = 10


def request(type_id: int, body: bytes) -> tuple[int, int, int, int, bytes]:
    global corr
    corr += 1
    return fa.ws_request(ws, MODBUS, type_id, corr, body)


def write(address: int, *values: int) -> bool:
    answer = request(WRITE_HOLDING, struct.pack("<HH", address, len(values)) + b"".join(struct.pack("<H", v & 0xFFFF) for v in values))
    return fa.ws_error_code(answer) is None and answer[4][:1] == b"\x01"


def registers() -> tuple[list[int], list[int]]:
    """Both tables, page by page (src/register_space.hpp)."""
    holding: list[int] = []
    inputs: list[int] = []
    total = None
    while total is None or len(holding) < total[0] or len(inputs) < total[1]:
        p = request(GET_REGISTERS, struct.pack("<HHHH", len(holding), 300, len(inputs), 300))[4]
        at, got = 0, []
        for _ in range(2):
            start, size, n = struct.unpack_from("<HHH", p, at)
            got.append((size, list(struct.unpack_from(f"<{n}H", p, at + 6))))
            at += 6 + 2 * n
        holding += got[0][1]
        inputs += got[1][1]
        total = (got[0][0], got[1][0])
    return holding, inputs


def s16(v: int) -> int:
    return v - 0x10000 if v & 0x8000 else v


def wait_for(pred, seconds: float):
    end = time.monotonic() + seconds
    while True:
        h, i = registers()
        if pred(h, i) or time.monotonic() > end:
            return h, i
        time.sleep(0.5)


try:
    check("DHCP lease", wait_log("dhcp: bound", 90), log[-5:])
    ws = fa.ws_open(net_test.DEVICE_IP, fa.admin_session(net_test.DEVICE_IP))
    h, i = registers()
    check("register map reaches the FU-20 block", len(h) > 361 and len(i) > 318, (len(h), len(i)))
    check("defaults: P1120 = 10 s", h[P1120] == 1000, h[P1120])
    check("enable", write(VFD_CONVEYOR_ENABLE, 1))
    check("P1040 = 20 Hz", write(P1040, 2000))
    check("BOP: ON", write(VFD_CONVEYOR_BOP_CMD, 1))
    # the emulator may run slower than real time: the ramp (4 s at P1120 = 10 s) takes longer on the wall clock
    h, i = wait_for(lambda h, i: abs(s16(i[R0021]) - 2000) < 5, 60)
    check("ramp up to 20 Hz (r0021)", abs(s16(i[R0021]) - 2000) < 5, s16(i[R0021]))
    check("BOP command answered 0", h[VFD_CONVEYOR_BOP_CMD] == 0, h[VFD_CONVEYOR_BOP_CMD])
    pwm = h[CONVEYOR_PWM]
    print(f"  ConveyorPwm at 20 Hz: {pwm} per mille, r0021 {s16(i[R0021]) / 100} Hz, ZSW1 {i[ZSW1]:#06x}")
    check("ConveyorPwm about 400 per mille", 360 <= pwm <= 420, pwm)
    check("BOP: OFF1", write(VFD_CONVEYOR_BOP_CMD, 2))
    h, i = wait_for(lambda h, i: s16(i[R0021]) == 0 and h[CONVEYOR_PWM] == 0, 60)
    check("ramp down to standstill, duty 0", s16(i[R0021]) == 0 and h[CONVEYOR_PWM] == 0, (s16(i[R0021]), h[CONVEYOR_PWM]))
    saves = sum("vfd_conveyor: parameters saved" in line for line in log)  # P1040 above was saved already
    check("P1120 = 2.5 s", write(P1120, 250))
    check("parameters saved 2 s after the change", wait_log("vfd_conveyor: parameters saved", 30, times=saves + 1), log[-5:])

    fa.ws_send(ws, struct.pack("<HHHH", 6, 3, 4, 0) + b"reset now\0")  # terminal
    check("reset requested", wait_log("terminal: reset requested", 10), log[-5:])
    if check("restarted", wait_log("dhcp: bound", 90, times=2), log[-5:]):
        check("parameters loaded", wait_log("vfd_conveyor: parameters loaded", 5), log[-5:])
        ws = fa.ws_open(net_test.DEVICE_IP, fa.admin_session(net_test.DEVICE_IP))
        h, i = registers()
        check("P1040 and P1120 survive the reset", s16(h[P1040]) == 2000 and h[P1120] == 250, (s16(h[P1040]), h[P1120]))
finally:
    stop.set()
    proc.kill()
    proc.wait()
print("--- firmware log (fu20, errors):")
for line in log:
    if "vfd_" in line or "ERR" in line:
        print("  " + line)
print("RESULT:", "PASS" if failures == 0 else f"FAIL ({failures})")
sys.exit(1 if failures else 0)
