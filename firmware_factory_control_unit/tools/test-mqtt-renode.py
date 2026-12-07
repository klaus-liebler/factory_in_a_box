#!/usr/bin/env python3
"""MQTT of the FCU firmware (docs/mqtt.md), end to end in Renode on the TAP adapter (rto5s/emulation/renode/
setup-tap.ps1): the settings come over the WebSocket like from the web page, this script is the broker.

  connect     status "online", values of the selected registers
  set / get   a written register is published on change, an unselected one on request
  errors      an invalid base topic is refused, the stored password does not go to another broker
  reset       the settings are still there (flash)
  registers   the register page of the web page reads a page, refuses a range beyond a table

  cmake --build --preset rev3 && python tools/test-mqtt-renode.py [--revision 1]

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
broker = net_test.MqttBroker()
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


MQTT, STATUS, SETTINGS, SET = 11, 1, 3, 5  # schema/best_binary_buffers/ids.txt
OK, INVALID, PASSWORD_NEEDED = 0, 1, 2
VALVE1 = 20  # holding register, generated/register_map.hpp
MODBUS, GET_REGISTERS = 4, 1  # schema/best_binary_buffers/ids.txt


def registers(holding_start: int, holding_count: int, input_start: int, input_count: int) -> tuple[int, int, list[int], int, int, list[int]] | int:
    """A page of the registers (modbus.cs, src/register_space.hpp); the error code if refused."""
    answer = fa.ws_request(ws, MODBUS, GET_REGISTERS, 9, struct.pack("<HHHH", holding_start, holding_count, input_start, input_count))
    if (code := fa.ws_error_code(answer)) is not None:
        return code
    p, at, out = answer[4], 0, []
    for _ in range(2):
        start, total, n = struct.unpack_from("<HHH", p, at)
        out += [start, total, list(struct.unpack_from(f"<{n}H", p, at + 6))]
        at += 6 + 2 * n
    return tuple(out)


def settings(host: str = net_test.HOST_IP, base: str = "fcu", keep_password: bool = False, password: str = "pw") -> bytes:
    def z(s: str) -> bytes:
        return s.encode() + b"\0"
    holding = bytearray(32)
    holding[VALVE1 // 8] = 1 << VALVE1 % 8
    return (struct.pack("<?HH?", True, 1883, 100, keep_password) + z(host) + z("user") + z("" if keep_password else password) + z(base)
            + struct.pack("<H", len(holding)) + holding + struct.pack("<H", 0))


try:
    check("DHCP lease", wait_log("dhcp: bound", 90), log[-5:])
    ws = fa.ws_open(net_test.DEVICE_IP, fa.admin_session(net_test.DEVICE_IP))

    def set_settings(**kw: object) -> int:
        return fa.ws_request(ws, MQTT, SET, 1, settings(**kw), 20)[4][0]

    r = set_settings(base="fcu/#")
    check("invalid base topic refused", r == INVALID, r)
    r = set_settings()
    check("settings accepted", r == OK, r)
    check("connected: status online", broker.wait_for("fcu/status", "online", 20), broker.published)
    check("subscribed", sorted(broker.subscribed) == ["fcu/get/#", "fcu/set/#"], broker.subscribed)
    check("login sent", b"user" in broker.will and broker.will.endswith(b"pw"), broker.will)
    check("stored in the flash", wait_log("mqtt: settings saved", 20), log[-5:])
    broker.send("fcu/set/Valve1", "1")
    check("set: the change is published", broker.wait_for("fcu/value/Valve1", '{"value":1', 10), broker.published)
    page = registers(0, 300, 0, 300)
    check("registers: a page of each table (at most 300), Valve1 written", isinstance(page, tuple)
          and len(page[2]) == min(300, page[1]) and len(page[5]) == min(300, page[4]) and page[2][VALVE1] == 1, page)
    if isinstance(page, tuple):
        tail = registers(page[1] - 3, 300, page[4] - 2, 300)  # the last three holding, the last two input registers
        check("registers: a page from a start to the end", isinstance(tail, tuple) and tail[0] == page[1] - 3
              and len(tail[2]) == 3 and len(tail[5]) == 2, tail)
        second = registers(VALVE1, 300, 0, 0)
        check("registers: from a start, the values of the first page", isinstance(second, tuple) and second[2][0] == 1
              and second[2][:280 - VALVE1] == page[2][VALVE1:280] and second[5] == [], second if not isinstance(second, tuple) else second[:2])
        check("registers: a start beyond the table is refused", registers(page[1] + 1, 1, 0, 0) == 4, page[1])
        check("registers: more than a page is refused", registers(0, 301, 0, 0) == 4)
    broker.send("fcu/get/FwVersionMajor", "")
    check("get: an unselected value once", broker.wait_for("fcu/value/FwVersionMajor", '{"value":', 10), broker.published)
    broker.send("fcu/set/FwVersionMajor", "1")
    check("set: read only", broker.wait_for("fcu/error", '{"name":"FwVersionMajor"', 10), broker.published)
    r = set_settings(host="192.168.77.9", keep_password=True)
    check("stored password not for another broker", r == PASSWORD_NEEDED, r)
    status = fa.ws_request(ws, MQTT, STATUS, 2)[4]
    check("status: online", status[0] == 5, status)
    answer = fa.ws_request(ws, MQTT, SETTINGS, 3)[4]
    check("settings never carry the password", b"pw" not in answer and answer[5] == 1, answer)

    fa.ws_send(ws, struct.pack("<HHHH", 6, 3, 4, 0) + b"reset now\0")  # terminal
    check("reset requested", wait_log("terminal: reset requested", 10), log[-5:])
    if check("restarted", wait_log("dhcp: bound", 90, times=2), log[-5:]):
        broker.published.clear()
        broker.client.shutdown(socket.SHUT_RDWR)  # the device forgot this connection, the broker serves one
        check("settings survive the reset", broker.wait_for("fcu/status", "online", 30), broker.published)
finally:
    stop.set()
    proc.kill()
    proc.wait()
print("--- firmware log (mqtt, errors):")
for line in log:
    if "mqtt" in line or "ERR" in line:
        print("  " + line)
print("RESULT:", "PASS" if failures == 0 else f"FAIL ({failures})")
sys.exit(1 if failures else 0)
