#!/usr/bin/env python3
"""The IEC 61131-3 PLC of the FCU firmware, end to end in Renode (no hardware): the firmware of
hardware revision 3 (STM32H743, rto5s' fcu_rev3-net.resc) or 2 (STM32H563, fcu-net.resc) runs on the
TAP adapter "rto5s-tap" (rto5s/emulation/renode/setup-tap.ps1); over wss:// (WsProtocol namespace
"plc") and Modbus TCP:

  - fieldbus mode: Modbus writes the outputs as before
  - an image built for another register map (I/O map hash) is refused
  - download of tools/plc-renode/test.img in chunks, commit into the flash slot
  - control source IEC: the outputs go to the safe state, Modbus writes to them and to the command
    registers are refused with exception 0x02 (Modbus) and to the terminal
  - a command register (Stepper1StartHoming) through the FCU library block FCU_StepperHome: the
    start reaches the firmware's homing, its answer the block (revision 3: the TMC2209 model homes the
    axis, 0; revision 1: no TMC2209 in the emulator, 3)
  - RUN: the program writes its outputs into the holding registers (32-bit value high word first),
    reads inputs, its variables are readable online
  - autostart: after a software reset the program runs again by itself - no browser, no download
  - STOP: safe state; control source fieldbus: Modbus writes the outputs again
  - the terminal command `plc`: the state; `plc source fieldbus`, `plc autostart off` through the PLC thread
  - the project source on the SD card (a FAT16 image): none at first, stored in chunks, read back the
    same, a chunk out of order refused, still there after the reset

  cmake --build --preset rev3 && python tools/test-plc-renode.py
  cmake --build --preset rev1 && python tools/test-plc-renode.py --revision 1

The image comes from `npm run plc:corpus` (web/src/plc-fcu/renode-fixture.test.ts). Exit code 0 = pass.
"""
import argparse
import base64
import json
import os
import re
import socket
import ssl
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
# revision 2 (STM32H563 with CH224K) was never built as hardware: not tested
ap.add_argument("--revision", type=int, choices=[1, 3], default=3)
ap.add_argument("--elf", type=Path, help="default: build/rev3 (revision 3), build/rev1 (1)")
ap.add_argument("--renode", default="C:/opt/renode/renode.exe")
args = ap.parse_args()
elf = args.elf or ROOT / f"build/rev{args.revision}/firmware_factory_control_unit.elf"
resc = "fcu_rev3-net.resc" if args.revision == 3 else "fcu-net.resc"
uid_at = 0x1FF1E800 if args.revision == 3 else 0x08FFF800  # STM32H743 / STM32H563 unique ID
# the one line per started homing (steppers.cpp: refresh_driver(); without a TMC2209 the refusal)
HOMING_STARTS = "stepper 1: before the homing" if args.revision == 3 else "stepper 1: homing not started"
TMC = args.revision == 3  # fcu_rev3.repl has the TMC2209 model on UART5 (rto5s TMC2209.cs), fcu.repl none
rto5s = ROOT / "rto5s"
sys.path.insert(0, str(rto5s / "emulation"))
import net_test  # noqa: E402  (DHCP/DNS/SNTP servers on the TAP side, WebSocket frames, Modbus TCP)
import fcu_auth  # noqa: E402  (tools/fcu_auth.py: login with the board archive's one-time password)

image = (ROOT / "tools/plc-renode/test.img").read_bytes()
meta = json.loads((ROOT / "tools/plc-renode/test.json").read_text(encoding="utf-8"))
assert zlib.crc32(image) == meta["crc"], "test.img and test.json do not match: npm run plc:corpus"

import fcu_identity  # noqa: E402  (tools/fcu_identity.py: the identity of the .elf's build)
ids, ids_path = fcu_identity.device_ids(elf)
uid = fcu_identity.chip_words(ids)
fcu_auth.use_device_ids(ids_path)  # its one-time password logs in



def fat16_image(path, total_sectors=65536):
    """An empty FAT16 file system without a partition table (a "superfloppy": rtos::fs::Fat
    mounts sector 0 as the boot sector): 512-byte sectors, 4 per cluster, 2 FATs, 512 root entries - 32 MB."""
    spc, reserved, fats, root_entries = 4, 1, 2, 512
    root_sectors = root_entries * 32 // 512
    fat_sectors = 64  # (65536 - 1 - 32) / 4 clusters, 2 bytes each: 63.96 sectors
    boot = bytearray(512)
    boot[0:3] = b"\xEB\x3C\x90"
    boot[3:11] = b"RTOOSFAT"
    struct.pack_into("<HBHBHHBHHHII", boot, 11, 512, spc, reserved, fats, root_entries,
                     0 if total_sectors > 0xFFFF else total_sectors, 0xF8, fat_sectors, 63, 255, 0,
                     total_sectors if total_sectors > 0xFFFF else 0)
    struct.pack_into("<BBBI11s8s", boot, 36, 0x80, 0, 0x29, 0x1234ABCD, b"NO NAME    ", b"FAT16   ")
    boot[510:512] = b"\x55\xAA"
    fat = bytearray(fat_sectors * 512)
    struct.pack_into("<HH", fat, 0, 0xFFF8, 0xFFFF)
    with open(path, "wb") as f:
        f.truncate(total_sectors * 512)
        f.write(boot)
        f.seek(reserved * 512)
        f.write(fat * fats)
    assert reserved + fats * fat_sectors + root_sectors < total_sectors


card_dir = tempfile.TemporaryDirectory()
card = Path(card_dir.name) / "card.img"
fat16_image(card)

with socket.socket() as s:
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
cmds = "; ".join([
    f"$bin=@{elf.as_posix()}",
    f"include @{(rto5s / 'emulation/renode' / resc).as_posix()}",
    f"sysbus WriteDoubleWord {uid_at:#x} {uid[0]:#x}",
    f"sysbus WriteDoubleWord {uid_at + 4:#x} {uid[1]:#x}",
    f"sysbus WriteDoubleWord {uid_at + 8:#x} {uid[2]:#x}",
    f"sysbus.sdmmc1 InsertCard @{card.as_posix()} true",
    f'emulation CreateServerSocketTerminal {port} "console" false',
    "connector Connect sysbus.usart3 console",
    "start",
])
stop = threading.Event()
net_test.start_servers(stop, [], [])
proc = subprocess.Popen([args.renode, "--disable-gui", "--plain", "--port", "-1", "-e", cmds],
                        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, stdin=subprocess.DEVNULL)
log = []


def pump(sock):
    buf = b""
    while True:
        try:
            d = sock.recv(4096)
        except TimeoutError:
            continue  # the connect timeout stays on the socket: a quiet console is no end
        except OSError:
            return
        if not d:
            return
        buf += d
        while b"\n" in buf:
            line, buf = buf.split(b"\n", 1)
            log.append(line.decode(errors="replace").rstrip("\r"))


deadline = time.monotonic() + 60
while True:
    try:
        con = socket.create_connection(("127.0.0.1", port), timeout=1)
        break
    except OSError:
        if time.monotonic() > deadline:
            proc.kill()
            sys.exit("no console")
        time.sleep(0.2)
con.settimeout(None)
threading.Thread(target=pump, args=(con,), daemon=True).start()

failures = 0


def check(name, ok, detail=""):
    global failures
    print(f"  [{'ok' if ok else 'FAIL'}] {name}{(': ' + detail) if detail else ''}")
    failures += 0 if ok else 1


def wait_log(text, seconds, after=0):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if any(text in line for line in log[after:]):
            return True
        time.sleep(0.2)
    return False


HEADER = 8  # BestBinaryBuffers frame header: namespace, type, correlation, flags (u16 each)
FLAG_ERROR = 1
ERROR_UNKNOWN_MESSAGE, ERROR_MALFORMED, ERROR_BUSY = 1, 2, 3


class WsError(Exception):
    """A generic error reply (FLAG_ERROR) to a request."""

    def __init__(self, code, message):
        super().__init__(f"error reply {code}: {message}")
        self.code = code


_cookie = None


def session_cookie():
    """An admin login (docs/security.md): the WebSocket opens for a logged-in session only, and the
    download needs presence - over the TAP network only with a firmware built with
    WebAuth:PresenceViaEthernet (dotnet run --project builder -- GenerateWebCredentials -- --presence-via-ethernet)."""
    global _cookie
    if _cookie is not None:
        # a reset of the device ends the session (RAM); on an open interface the WebSocket would still open,
        # as the open programmer instead of the admin
        s = fcu_auth.request(net_test.DEVICE_IP, "GET", "/api/session", cookie=_cookie)
        if s.status != 200 or json.loads(s.body).get("open"):
            _cookie = None
    if _cookie is None:
        _cookie = fcu_auth.admin_session(net_test.DEVICE_IP)
        s = fcu_auth.request(net_test.DEVICE_IP, "GET", "/api/session", cookie=_cookie)
        if not json.loads(s.body).get("present"):
            sys.exit("the firmware does not count Ethernet as presence: build it with WebAuth:PresenceViaEthernet "
                     "(dotnet run --project builder -- GenerateWebCredentials -- --presence-via-ethernet)")
    return _cookie


class Ws:
    """wss://device/ws with request/response matched by the correlation id of the frame header."""

    def __init__(self, relogin=True):
        global _cookie
        cookie = session_cookie()
        ctx = ssl.create_default_context()
        ctx.check_hostname = False
        ctx.verify_mode = ssl.CERT_NONE
        self.tls = ctx.wrap_socket(socket.create_connection((net_test.DEVICE_IP, 443), timeout=30), server_hostname="fcu.local")
        key = base64.b64encode(os.urandom(16)).decode()
        self.tls.sendall((f"GET /ws HTTP/1.1\r\nHost: fcu.local\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                          f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\nOrigin: https://fcu.local\r\n"
                          f"Cookie: {fcu_auth.COOKIE}={cookie}\r\n\r\n").encode())
        head = b""
        while b"\r\n\r\n" not in head:
            head += self.tls.recv(1024)
        head, rest = head.split(b"\r\n\r\n", 1)
        if b" 101 " not in head.split(b"\r\n")[0]:
            self.tls.close()
            if relogin:  # a reset of the device ended the login session (sessions live in RAM): log in again
                _cookie = None
                self.__init__(relogin=False)
                return
            raise ConnectionError("no WebSocket upgrade")
        self.reader = net_test.WsReader(self.tls)
        self.reader.buf = rest
        self.req = 100

    def call(self, ns, type_id, body, answer_type, timeout=30):
        """The payload of the answer (header: namespace, type, correlation, flags); WsError for an error reply."""
        self.req += 1
        net_test.ws_send(self.tls, struct.pack("<HHHH", ns, type_id, self.req, 0) + body)
        self.tls.settimeout(timeout)
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            opcode, p = self.reader.frame()
            if opcode != 2 or len(p) < HEADER or struct.unpack_from("<H", p, 4)[0] != self.req:
                continue
            a_ns, a_type, _, flags = struct.unpack_from("<HHHH", p)
            if flags & FLAG_ERROR:
                code = struct.unpack_from("<H", p, HEADER)[0]
                raise WsError(code, cstr(p, HEADER + 2)[0])
            if (a_ns, a_type) == (ns, answer_type):
                return p[HEADER:]
        raise TimeoutError(f"no answer {ns}/{answer_type}")

    def close(self):
        try:
            self.tls.close()
        except OSError:
            pass


PLC = 7
STATES = {0: "NO_PROGRAM", 1: "STOP", 2: "RUN", 3: "ERROR", 4: "HALTED"}
CMD = {"run": 1, "stop": 2, "reset_warm": 3, "fieldbus": 5, "iec": 6, "autostart_on": 7, "autostart_off": 8,
       "continue": 10, "step_into": 11, "step_over": 12, "step_out": 13}


def cstr(b, pos):
    end = b.index(0, pos)
    return b[pos:end].decode(), end + 1


def status(ws):
    r = ws.call(PLC, 1, b"", 2)
    state, source, autostart, cycle_ms, cycles, last, mx, img, proj, iomap, trap, trap_code, trap_pc, max_img, data = \
        struct.unpack_from("<BBBHIIIIIIBHIII", r, 0)
    forces, leased = struct.unpack_from("<BB", r, struct.calcsize("<BBBHIIIIIIBHIII"))
    return {"state": STATES[state], "iec": source == 1, "autostart": bool(autostart), "cycles": cycles, "image": img,
            "trap": trap, "instructions": last, "forces": forces, "leased_by_other": bool(leased)}


def force(ws, name, value_bytes):
    """ForceRequest 17 -> 18 for a variable of test.json's symbols."""
    body = struct.pack("<IH", meta["symbols"][name], len(value_bytes)) + value_bytes
    return ok_message(ws.call(PLC, 17, body, 18))


def unforce(ws, name=None):
    """UnforceRequest 19 -> 20; without a name every force."""
    return ok_message(ws.call(PLC, 19, struct.pack("<I", meta["symbols"][name] if name else 0xFFFFFFFF), 20))


def breakpoints(ws, offsets):
    """BreakpointsRequest 21 -> 22: code offsets (test.json's statements)."""
    return ok_message(ws.call(PLC, 21, struct.pack(f"<H{len(offsets)}I", len(offsets), *offsets), 22))


def halt_info(ws):
    """HaltRequest 23 -> 24: (halted, reason, pc, return pcs)."""
    r = ws.call(PLC, 23, b"", 24)
    halted, reason, pc, n = struct.unpack_from("<BBIH", r, 0)
    return bool(halted), reason, pc, list(struct.unpack_from(f"<{n}I", r, 8))


def watch(ws, generation, ranges):
    """WatchRequest (25/26): generation, the addresses, the lengths."""
    body = struct.pack(f"<HH{len(ranges)}IH{len(ranges)}H", generation, len(ranges), *(a for a, _ in ranges), len(ranges), *(n for _, n in ranges))
    return ok_message(ws.call(PLC, 25, body, 26))


def watch_frames(ws, seconds):
    """The WatchValues events (27) arriving within `seconds`: (generation, cycles, state, data)."""
    out = []
    end = time.monotonic() + seconds
    ws.tls.settimeout(0.2)
    while time.monotonic() < end:
        try:
            opcode, p = ws.reader.frame()
        except (TimeoutError, socket.timeout, ssl.SSLError):
            continue
        if opcode == 2 and len(p) >= HEADER + 9 and struct.unpack_from("<HH", p) == (PLC, 27):
            generation, cycles, state, count = struct.unpack_from("<HIBH", p, HEADER)
            out.append((generation, cycles, state, p[HEADER + 9:HEADER + 9 + count]))
    return out


def ok_message(r):
    msg, _ = cstr(r, 1)
    return r[0] == 1, msg


def control(ws, name):
    return ok_message(ws.call(PLC, 3, struct.pack("<B", CMD[name]), 4))


def term(ws, line):
    """A terminal command line (namespace terminal: CommandRequest 3 -> CommandResponse 4)."""
    r = ws.call(6, 3, line.encode() + b"\0", 4)
    out, _ = cstr(r, 1)
    return r[0] == 1, out


def put_project(ws, data, chunks=None, name=""):
    """PutProjectRequest 13 -> 14 in 1 KB chunks (or the given (offset, length) chunks); the last answer.
    name "": the source of the program, else a project of the device's list."""
    for offset, length in chunks or [(o, min(1024, len(data) - o)) for o in range(0, len(data), 1024)]:
        chunk = data[offset:offset + length]
        body = name.encode() + b"\0" + struct.pack("<IIH", len(data), offset, len(chunk)) + chunk
        ok, msg = ok_message(ws.call(PLC, 13, body, 14))
        if not ok:
            return False, f"offset {offset}: {msg}"
    return True, ""


def list_projects(ws):
    """ListProjectsRequest 28 -> 29, all pages: ({name: bytes} or None, message)."""
    found = {}
    while True:
        r = ws.call(PLC, 28, struct.pack("<H", len(found)), 29)
        ok, total, count, _size = struct.unpack_from("<BHHI", r, 0)
        pos = 9
        for _ in range(count):
            _cls, = struct.unpack_from("<H", r, pos)
            name, pos = cstr(r, pos + 2)
            found[name], = struct.unpack_from("<I", r, pos)
            pos += 4
        msg, _ = cstr(r, pos)
        if not ok:
            return None, msg
        if count == 0 or len(found) >= total:
            return found, ""


def delete_project(ws, name):
    """DeleteProjectRequest 30 -> 31."""
    return ok_message(ws.call(PLC, 30, name.encode() + b"\0", 31))


def get_project(ws, name=""):
    """GetProjectRequest 15 -> 16 until complete: (bytes or None, message)."""
    out = b""
    total = 1
    while len(out) < total:
        r = ws.call(PLC, 15, name.encode() + b"\0" + struct.pack("<I", len(out)), 16)
        ok, total, offset, count = struct.unpack_from("<BIIH", r, 0)
        data = r[11:11 + count]
        msg, _ = cstr(r, 11 + count)
        if not ok:
            return None, msg
        if offset != len(out) or (count == 0 and len(out) < total):
            return None, f"chunk at {offset}, {count} bytes, {len(out)} of {total}"
        out += data
    return out, ""


PROJECT = json.dumps({"format": 1, "name": "Renode",
                      "objects": [{"id": "plc_prg", "name": "PLC_PRG", "kind": "PRG", "lang": "ST",
                                   "decl": "PROGRAM PLC_PRG\nVAR\n" + "".join(f"    v{i} : INT; (* \u00e4 *)\n" for i in range(80)) + "END_VAR",
                                   "body": "v0 := v0 + 1;\n"}],
                      "tasks": [{"name": "MainTask", "intervalCycles": 1, "programs": ["PLC_PRG"]}]},
                     ensure_ascii=False).encode()


read_generation = 0x8000


def read_var(ws, name, fmt):
    """A variable's value, as the IDE gets it: a watch subscription of it, its first WatchValues, then none."""
    global read_generation
    read_generation = (read_generation + 1) & 0xFFFF
    gen = read_generation
    ok, _ = watch(ws, gen, [(meta["symbols"][name], struct.calcsize(fmt))])
    if not ok:
        return None
    value = None
    end = time.monotonic() + 3
    while value is None and time.monotonic() < end:
        for g, _, _, data in watch_frames(ws, 0.15):
            if g == gen and len(data) == struct.calcsize(fmt):
                value = struct.unpack(fmt, data)[0]
                break
    watch(ws, gen, [])
    return value


def download(ws, image=image):
    total = len(image)
    for offset in range(0, total, 1024):
        chunk = image[offset:offset + 1024]
        ok, msg = ok_message(ws.call(PLC, 5, struct.pack("<IIH", total, offset, len(chunk)) + chunk, 6))
        if not ok:
            return False, f"chunk {offset}: {msg}"
    return ok_message(ws.call(PLC, 7, struct.pack("<II", total, zlib.crc32(image)), 8, timeout=60))


def until(probe, seconds=20, step=0.2):
    """Polls probe() until it returns something truthy (the emulators run slower than real time:
    no fixed waits for emulated time); returns the last value."""
    end = time.monotonic() + seconds
    while True:
        v = probe()
        if v or time.monotonic() > end:
            return v
        time.sleep(step)


def modbus_write(mb, reg, value):
    """None: written, else the exception code."""
    r = mb.write(reg, value)
    return None if r[0] == 0x06 else r[1]


def holding(mb, reg, count=1):
    return mb.read(0x03, reg, count)


CONVEYOR, VALVE2, VALVE3, STEPPER1_TARGET, STEPPER2_TARGET, HOMING1, MISSION = 40, 21, 22, 61, 65, 69, 110
STEPPER1_STATUS = 242  # input register, bit 5: homed
WS2812_PATTERN1, WS2812_PIXEL1 = 100, 102

ws = mb = None
try:
    check("DHCP lease", wait_log("dhcp: bound", 90))
    check("PLC thread up, no program", wait_log("plc: no program", 30))
    ws = Ws()
    mb = net_test.ModbusClient()

    if TMC:  # revision 3: the CH224Q (rto5s CH224Q.cs: PD, 3 A) over I2C3, the INA226's 24 V
        pd = mb.read(0x04, 114, 5)  # PWR_PD_VOLTAGE_MV, _CURRENT_MA, _STATUS, PWR_STATUS, PWR_PD_PROTOCOL
        check("USB-PD over I2C (CH224Q): 24 V, 3000 mA, contract held, protocol PD",
              pd == [24000, 3000, 0, 0, 0x08], str(pd))
        check("log: the CH224Q found", any("CH224Q at 0x22: PD" in line for line in log))

    st = status(ws)
    check("status: NO_PROGRAM, fieldbus", st["state"] == "NO_PROGRAM" and not st["iec"], str(st))
    check("fieldbus mode: Modbus writes the conveyor", modbus_write(mb, CONVEYOR, 500) is None and holding(mb, CONVEYOR) == [500])
    # WS2812 pixel command (src/ws2812.hpp): one FC16 write of index and RGB565; the write hook applies
    # it at once and answers "ready", the pattern register reads 0xFFFF; a write of one word is no command
    check("WS2812 pixel register reads ready at the start", holding(mb, WS2812_PIXEL1, 2) == [0xFFFF, 0xFFFF])
    check("WS2812: pattern 3, then LED 5 by FC16 -> pattern 0xFFFF, pixel ready",
          modbus_write(mb, WS2812_PATTERN1, 3) is None
          and mb.request(struct.pack(">BHHB2H", 0x10, WS2812_PIXEL1, 2, 4, 5, 0xF800))[0] == 0x10
          and holding(mb, WS2812_PATTERN1) == [0xFFFF] and holding(mb, WS2812_PIXEL1, 2) == [0xFFFF, 0xFFFF])
    check("WS2812: half a pixel (FC06) is no command", modbus_write(mb, WS2812_PIXEL1 + 1, 0x001F) is None
          and holding(mb, WS2812_PIXEL1, 2) == [0xFFFF, 0x001F] and holding(mb, WS2812_PATTERN1) == [0xFFFF])
    check("WS2812: a pattern again replaces the single LEDs", modbus_write(mb, WS2812_PATTERN1, 0) is None
          and holding(mb, WS2812_PATTERN1) == [0])

    # a request that cannot be served gets an error reply with its correlation, not silence
    def error_code(ns, type_id, body):
        try:
            ws.call(ns, type_id, body, 0xFFFF, timeout=5)
        except WsError as e:
            return e.code
        return None
    check("protocol: unknown PLC message -> error reply UnknownMessage", error_code(PLC, 999, b"") == ERROR_UNKNOWN_MESSAGE)
    check("protocol: unknown namespace -> error reply UnknownMessage", error_code(4711, 1, b"") == ERROR_UNKNOWN_MESSAGE)
    check("protocol: truncated UploadRequest -> error reply Malformed", error_code(PLC, 5, b"\x01") == ERROR_MALFORMED)
    check("protocol: the connection still works", status(ws)["state"] == "NO_PROGRAM")

    # the same image, built for another register map (I/O map hash changed, CRC fixed up)
    foreign = bytearray(image)
    struct.pack_into("<I", foreign, 24, struct.unpack_from("<I", image, 24)[0] ^ 1)
    struct.pack_into("<I", foreign, 16, zlib.crc32(foreign[20:]))
    ok, msg = download(ws, bytes(foreign))
    check("an image built for another register map is refused", not ok and "register map" in msg, msg)
    check("... and nothing is loaded", status(ws)["image"] == 0)

    # the project source on the SD card (docs/plc-iec61131.md 4.5)
    data, msg = get_project(ws)
    check("project: none on a new card", data is None and "no project stored" in msg, msg)
    ok, msg = put_project(ws, PROJECT)
    check(f"project: stored on the SD card ({len(PROJECT)} bytes, {(len(PROJECT) + 1023) // 1024} chunks)", ok, msg)
    data, msg = get_project(ws)
    check("project: read back the same", data == PROJECT, msg or f"{len(data or b'')} bytes")
    ok, msg = put_project(ws, PROJECT, [(0, 1024), (2048, 100)])
    check("project: a chunk out of order is refused", not ok and "out of order" in msg, msg)
    data, msg = get_project(ws)
    check("project: the refused upload left the stored one", data == PROJECT, msg)

    # the device's project list (/PLC/PROJECTS)
    found, msg = list_projects(ws)
    check("project list: empty on a new card (the program's source is not in it)", found == {}, msg or str(found))
    second = PROJECT.replace(b'"Renode"', b'"Zweites Projekt"')
    ok, msg = put_project(ws, PROJECT, name="Renode Demo")
    ok2, msg2 = put_project(ws, second, name="Zweites Projekt")
    check("project list: two projects stored under their names", ok and ok2, msg or msg2)
    found, msg = list_projects(ws)
    check("project list: both with their sizes", found == {"Renode Demo": len(PROJECT), "Zweites Projekt": len(second)}, msg or str(found))
    data, msg = get_project(ws, "Zweites Projekt")
    check("project list: read back a project by its name", data == second, msg)
    ok, msg = put_project(ws, PROJECT, name="a/b")
    check("project list: a name with a slash is refused", not ok and "project name" in msg, msg)
    ok, msg = delete_project(ws, "Renode Demo")
    found, msg2 = list_projects(ws)
    check("project list: delete", ok and found == {"Zweites Projekt": len(second)}, msg or msg2 or str(found))
    data, msg = get_project(ws)
    check("project list: the program's source is untouched", data == PROJECT, msg)

    ok, msg = download(ws)
    check("download and commit into the flash slot", ok, msg)
    check("log: program stored", wait_log("plc: program stored", 10))
    st = status(ws)
    check("status: STOP with the image", st["state"] == "STOP" and st["image"] == len(image), str(st))

    ok, msg = control(ws, "iec")
    check("control source IEC", ok, msg)
    check("IEC: outputs in the safe state", holding(mb, CONVEYOR) == [0])
    check("IEC: Modbus write to an output -> exception 02", modbus_write(mb, CONVEYOR, 7) == 0x02)
    check("IEC: the refused write changed nothing", holding(mb, CONVEYOR) == [0])
    check("IEC: Modbus write to a command register -> exception 02 (the program's)", modbus_write(mb, MISSION, 1) == 0x02
          and modbus_write(mb, HOMING1, 1) == 0x02)
    # the terminal writes like a protocol: the register bank's write filter refuses it too
    ok, out = term(ws, "pwm conveyor 500")
    check("IEC: terminal 'pwm' to an output is refused", ok and "controlled by the IEC program" in out, out)
    ok, out = term(ws, f"reg h {CONVEYOR} 7")
    check("IEC: terminal 'reg h' to an output is refused, nothing changed",
          ok and "controlled by the IEC program" in out and holding(mb, CONVEYOR) == [0], out)
    if TMC:
        # the program's homing start counts only when the boot homing of stepper 1 is over (it homes after
        # stepper 2, about 10 s; a start while it runs is part of it)
        check("steppers homed at the start", until(lambda: mb.read(0x04, STEPPER1_STATUS, 1)[0] & 0x20, 60) is not None)
    run_mark = len(log)

    ok, msg = control(ws, "run")
    check("RUN", ok, msg)
    until(lambda: status(ws)["cycles"] >= 10)
    st = status(ws)
    check("status: RUN, cycles counting", st["state"] == "RUN" and st["cycles"] >= 10, str(st))
    check("output ConveyorPwm = 123 in the holding register", holding(mb, CONVEYOR) == [123], str(holding(mb, CONVEYOR)))
    check("output Valve2 = TRUE", holding(mb, VALVE2) == [1])
    check("32-bit output Stepper1Target = 70000: high word first", holding(mb, STEPPER1_TARGET, 2) == [1, 4464],
          str(holding(mb, STEPPER1_TARGET, 2)))
    n1 = read_var(ws, "PLC_PRG.n", "<i")
    n2 = until(lambda: (lambda v: v if v is not None and n1 is not None and v > n1 else None)(read_var(ws, "PLC_PRG.n", "<i")))
    check("online value: the cycle counter n grows", n1 is not None and n2 is not None and n2 > n1, f"{n1} -> {n2}")
    t1 = read_var(ws, "PLC_PRG.tick", "<H")
    timer_tick = mb.read(0x04, 10, 1)[0]
    check("input TimerTick reaches the program", t1 is not None and t1 != 0, f"tick {t1}, register {timer_tick}")

    # watch subscriptions (docs/plc-iec61131.md 10.3): pushed after cycles, at most 10 Hz, consistent
    n_addr = meta["symbols"]["PLC_PRG.n"]
    ok, msg = watch(ws, 0x1234, [(n_addr, 4)])
    check("watch: subscription accepted", ok, msg)
    # at least 10 pushes - the emulators run slower than real time (the H563 much slower): the rate is
    # measured by the device's cycle counter, not by the wall clock
    frames = []
    end = time.monotonic() + 60
    while len(frames) < 10 and time.monotonic() < end:
        frames += watch_frames(ws, 1.0)
    gens = {f[0] for f in frames}
    pairs = [(f[1], struct.unpack_from("<i", f[3])[0]) for f in frames if len(f[3]) == 4]
    gaps = [b[1] - a[1] for a, b in zip(frames, frames[1:])]
    check("watch: values pushed, never faster than every 100 ms (2 cycles of 50 ms, by the device's counter)",
          len(frames) >= 10 and min(gaps, default=0) >= 2, f"{len(frames)} pushes, cycle gaps {sorted(set(gaps))}")
    check("watch: the generation is echoed, the state is RUN", gens == {0x1234} and all(f[2] == 2 for f in frames), f"{gens}")
    check("watch: n grows from push to push", all(b[1] > a[1] for a, b in zip(pairs, pairs[1:])), str(pairs[:5]))
    check("watch: consistent - n and the device's cycle counter from the same cycle end",
          len({c - n for c, n in pairs}) == 1, str({c - n for c, n in pairs}))
    ok, msg = watch(ws, 0x1235, [(n_addr, 1024), (n_addr, 4)])
    check("watch: more than 1024 bytes refused", not ok and "1024" in msg, msg)
    ok, msg = watch(ws, 0x1236, [])
    check("watch: an empty list ends the subscription", ok and not watch_frames(ws, 0.6), msg)
    # a closed session's subscription ends with it - a new session that reuses its id gets nothing
    ws2 = Ws()
    ok, msg = watch(ws2, 7, [(n_addr, 4)])
    got2 = len(watch_frames(ws2, 0.6))
    ws2.close()
    time.sleep(0.5)
    ws3 = Ws()
    status(ws3)
    leaked = watch_frames(ws3, 1.0)
    ws3.close()
    check("watch: a closed session's subscription does not reach the next session", ok and got2 > 0 and not leaked,
          f"{got2} frames before close, {len(leaked)} after")
    lamps = set()
    until(lambda: lamps.add(holding(mb, VALVE3)[0]) or lamps == {0, 1}, step=0.1)
    check("the TON blinks Valve3", lamps == {0, 1}, str(lamps))
    # the program's homing start went to the register once (no stale answer: the firmware logs this start)
    check("command: the homing started by FCU_StepperHome reaches the firmware",
          wait_log("stepper 1: hom", 20, run_mark))
    until(lambda: read_var(ws, "PLC_PRG.home.Busy", "<B") == 0)
    done, error, error_id = (read_var(ws, f"PLC_PRG.home.{v}", f) for v, f in (("Done", "<B"), ("Error", "<B"), ("ErrorID", "<H")))
    answer = holding(mb, HOMING1)
    if TMC:
        check("command: the block has the firmware's answer (the TMC2209 model homes the axis: Done)",
              done == 1 and error == 0 and answer == [0], f"Done {done} Error {error} ErrorID {error_id}, register {answer}")
    else:
        check("command: the block has the firmware's answer (no TMC2209 in the emulator: Error 3)",
              done == 0 and error == 1 and error_id == 3 and answer == [3], f"Done {done} Error {error} ErrorID {error_id}, register {answer}")
    time.sleep(1)
    check("command: written only on the edge - the answer stays (no second start)", holding(mb, HOMING1) == answer
          and sum(HOMING_STARTS in line for line in log[run_mark:]) == 1,
          f"register {holding(mb, HOMING1)}, {sum(HOMING_STARTS in line for line in log[run_mark:])} starts")
    move_fields = (("Busy", "<B"), ("Error", "<B"), ("ErrorID", "<H"))
    if TMC:
        # FCU_StepperMoveAbsolute on axis 2: referenced (homed at the start) - the target goes to the register
        until(lambda: holding(mb, STEPPER2_TARGET, 2) == [0, 1000] and read_var(ws, "PLC_PRG.move.Busy", "<B") == 0)
        move = [read_var(ws, f"PLC_PRG.move.{v}", f) for v, f in move_fields]
        check("FCU_StepperMoveAbsolute: referenced axis -> done without error, the target in the register",
              move == [0, 0, 0] and holding(mb, STEPPER2_TARGET, 2) == [0, 1000],
              f"Busy/Error/ErrorID {move}, target {holding(mb, STEPPER2_TARGET, 2)}")
    else:
        # FCU_StepperMoveAbsolute on axis 2: the firmware's status says "not referenced" (no TMC2209, no homing)
        until(lambda: read_var(ws, "PLC_PRG.move.Error", "<B") == 1)
        move = [read_var(ws, f"PLC_PRG.move.{v}", f) for v, f in move_fields]
        check("FCU_StepperMoveAbsolute: axis not referenced -> Error, ErrorID 1, the target untouched",
              move == [0, 1, 1] and holding(mb, STEPPER2_TARGET, 2) == [0, 0],
              f"Busy/Error/ErrorID {move}, target {holding(mb, STEPPER2_TARGET, 2)}")

    # forcing (docs/plc-iec61131.md 10.3): an output beats the program, an input the input image
    ok, msg = force(ws, "ConveyorPwm", struct.pack("<H", 777))
    check("force: output ConveyorPwm := 777 (the program writes 123)", ok and until(lambda: holding(mb, CONVEYOR) == [777]), msg)
    ok, msg = force(ws, "TimerTick", struct.pack("<H", 4242))
    check("force: input TimerTick := 4242 reaches the program", ok and until(lambda: read_var(ws, "PLC_PRG.tick", "<H") == 4242), msg)
    check("force: the status counts 2", status(ws)["forces"] == 2)
    # a second browser: may watch, not change (debug lease)
    ws2 = Ws()
    st2 = status(ws2)
    check("lease: the second browser sees the forces and the lease", st2["forces"] == 2 and st2["leased_by_other"], str(st2))
    ok, msg = force(ws2, "ConveyorPwm", struct.pack("<H", 1))
    check("lease: its force is refused", not ok and "another browser" in msg, msg)
    ok, msg = control(ws2, "stop")
    check("lease: its STOP is refused", not ok and "another browser" in msg, msg)
    check("lease: the first browser holds it", not status(ws)["leased_by_other"])
    ok, msg = unforce(ws, "ConveyorPwm")
    check("unforce one: the program's 123 again", ok and until(lambda: holding(mb, CONVEYOR) == [123]), msg)
    ok, msg = unforce(ws)
    check("unforce all: none left, the lease free", ok and status(ws)["forces"] == 0 and not status(ws2)["leased_by_other"], msg)
    # the lease ends with the WebSocket, the forces stay
    ok, msg = force(ws2, "ConveyorPwm", struct.pack("<H", 555))
    check("lease: the second browser forces now", ok and until(lambda: holding(mb, CONVEYOR) == [555]), msg)
    ws2.close()
    until(lambda: not status(ws)["leased_by_other"])
    st = status(ws)
    check("lease: ends with its WebSocket, the force stays", st["forces"] == 1 and not st["leased_by_other"]
          and holding(mb, CONVEYOR) == [555], str(st))
    ok, msg = term(ws, "plc unforce")
    check("terminal 'plc unforce' releases it", ok and until(lambda: status(ws)["forces"] == 0)
          and until(lambda: holding(mb, CONVEYOR) == [123]), msg)

    # breakpoints and single step (docs/plc-iec61131.md 10.3): the C++ VM halts inside the cycle
    at_n, at_tick = meta["statements"]["n"], meta["statements"]["tick"]
    ok, msg = breakpoints(ws, [at_n])
    check("breakpoint set", ok and until(lambda: status(ws)["state"] == "HALTED"), msg)
    halted, reason, pc, returns = halt_info(ws)
    check("HALTED at the breakpoint (pc, reason, the program's own call)",
          halted and reason == 1 and pc == at_n and returns == [0xFFFFFFFF], f"{halted} {reason} {pc} {returns}")
    cycles0, n0 = status(ws)["cycles"], read_var(ws, "PLC_PRG.n", "<i")
    tick_reg = mb.read(0x04, 10, 1)[0]
    time.sleep(1)
    check("HALTED: no cycle, the I/O cycle runs on, the outputs keep their values",
          status(ws)["cycles"] == cycles0 and mb.read(0x04, 10, 1)[0] != tick_reg and holding(mb, CONVEYOR) == [123])
    ws2 = Ws()
    ok, msg = control(ws2, "step_over")
    check("HALTED: another browser may not step (lease)", not ok and "another browser" in msg, msg)
    ws2.close()
    ok, msg = control(ws, "step_over")
    halted, reason, pc, _ = halt_info(ws)
    check("step over: halted at the next statement, the one before ran",
          ok and halted and reason == 2 and pc == at_tick and read_var(ws, "PLC_PRG.n", "<i") == n0 + 1, f"{msg} {pc}")
    ok, msg = control(ws, "continue")
    until(lambda: halt_info(ws)[0])  # the rest of the cycle ran; the next I/O cycle starts the next one
    halted, reason, pc, _ = halt_info(ws)
    check("continue: the cycle ends, the next one halts at the breakpoint again",
          ok and halted and reason == 1 and pc == at_n and status(ws)["cycles"] == cycles0 + 1, f"{msg} {pc}")
    ok, msg = control(ws, "run")
    check("RUN while HALTED is refused", not ok and "halted" in msg, msg)
    ok, msg = breakpoints(ws, [])
    check("breakpoints cleared: still HALTED (it never goes on by itself)", ok and status(ws)["state"] == "HALTED", msg)
    ok, msg = term(ws, "plc continue")
    check("terminal 'plc continue': RUN again", ok and until(lambda: status(ws)["state"] == "RUN")
          and until(lambda: status(ws)["cycles"] > cycles0 + 3), msg)
    ok, msg = breakpoints(ws, [at_tick])
    check("STOP from HALTED: breakpoint set", ok and until(lambda: status(ws)["state"] == "HALTED"), msg)
    ok, msg = control(ws, "stop")
    check("STOP from HALTED: STOP, the breakpoints gone", ok and status(ws)["state"] == "STOP"
          and not halt_info(ws)[0], msg)
    ok, msg = control(ws, "run")
    check("RUN again: no halt (STOP cleared the breakpoints)", ok and until(lambda: status(ws)["cycles"] > 0)
          and time.sleep(1) is None and status(ws)["state"] == "RUN", msg)

    ok, msg = control(ws, "autostart_on")
    check("autostart on (journal in the flash slot)", ok, msg)
    # a software reset: the program must come back by itself - no browser, no download
    mark = mark_reset = len(log)
    try:
        ws.call(6, 3, b"reset now\0", 4, timeout=5)
    except (TimeoutError, OSError, ConnectionError):
        pass
    ws.close()
    mb.close()
    ws = mb = None
    check("reset", wait_log("plc: program loaded, control source IEC 61131, autostart on", 60, mark))
    check("after the reset: RUN by itself", wait_log("plc: RUN", 10, mark))
    check("DHCP lease again", wait_log("dhcp: bound", 90, mark))
    time.sleep(1)
    ws = Ws()
    mb = net_test.ModbusClient()
    until(lambda: holding(mb, CONVEYOR) == [123])
    st = status(ws)
    check("status after the reset: RUN, IEC, autostart", st["state"] == "RUN" and st["iec"] and st["autostart"], str(st))
    check("outputs again from the program", holding(mb, CONVEYOR) == [123])
    data, msg = get_project(ws)
    check("project: still on the SD card after the reset", data == PROJECT, msg)

    ok, msg = force(ws, "ConveyorPwm", struct.pack("<H", 321))
    check("force before STOP", ok and status(ws)["forces"] == 1, msg)
    ok, msg = control(ws, "stop")
    check("STOP", ok, msg)
    check("STOP releases every force", status(ws)["forces"] == 0)
    check("STOP: outputs in the safe state", holding(mb, CONVEYOR) == [0] and holding(mb, VALVE2) == [0])
    check("STOP: the 32-bit stepper target keeps its value (no new target)", holding(mb, STEPPER1_TARGET, 2) == [1, 4464])
    # the terminal command `plc`: the state directly, commands through the PLC thread (result in the log)
    ok, out = term(ws, "plc")
    check("terminal plc: the state", ok and "STOP, control source IEC 61131, autostart on" in out, out)
    ok, out = term(ws, "plc reset")
    check("terminal plc reset without warm|cold: refused as wrong arguments", not ok, out)
    mark = len(log)
    ok, out = term(ws, "plc source fieldbus")
    check("terminal plc source fieldbus: sent", ok and "sent to the PLC thread" in out, out)
    check("terminal plc source fieldbus: done (log)", wait_log("plc: terminal command done (STOP, control source fieldbus", 10, mark))
    check("control source fieldbus (status)", not status(ws)["iec"])
    check("fieldbus again: Modbus writes the conveyor", modbus_write(mb, CONVEYOR, 250) is None and holding(mb, CONVEYOR) == [250])
    mark = len(log)
    ok, out = term(ws, "plc autostart off")
    check("terminal plc autostart off: done (log)", ok and wait_log("autostart off)", 10, mark), out)
    check("autostart off (status)", not status(ws)["autostart"])

    # ---- the stepper test bench (ws::stepper, page "Schrittmotoren"): no TMC2209 in the emulator,
    # the steps themselves are real (TIM + DMA make the edges, the position counts them)
    STP = 8

    def stp_status(axis):
        r = ws.call(STP, 11, struct.pack("<B", axis), 12)
        # StatusResponse (schema/best_binary_buffers/stepper.cs), all of it: another length is another format
        tmc_ok, pos, moving, manual, homing, homed, result, by_diag, _, _, _, _, has_diag, enabled, drv, sg, tstep, pwm, gstat, uptime, \
            stalled, _, limited, stroke_min, stroke_max = struct.unpack("<BiBBBBBBHHHBBBIHIIBIBHBii", r)
        return {"tmc_ok": bool(tmc_ok), "position": pos, "moving": bool(moving), "manual": bool(manual), "homing": bool(homing),
                "homed": bool(homed), "result": result, "has_diag": bool(has_diag), "enabled": bool(enabled),
                "stall_stopped": bool(stalled), "stroke": (stroke_min, stroke_max) if limited else None}

    def stp_settings(axis, write, profile, microsteps=16, stroke_fs=0):
        # stroke 0: no software limit - the moves below go beyond the end stop stepper 1 homes at (position 0)
        settings = struct.pack("<BBBBBIBBHBIBBBBBB", 12, 4, 6, 20, 0, 0, 1, 1, microsteps, 100, 0, 0, 5, 2, 0, 0, 0)
        homing = struct.pack("<hBH", 200, 100, 20000)  # stepper 1's defaults (axis_config.hpp)
        limits = struct.pack("<HBBH", stroke_fs, 0, 120, 200)
        r = ws.call(STP, 1, struct.pack("<BB", axis, 1 if write else 0) + settings + struct.pack("<IIIB", *profile) + homing + limits, 2)
        ok, msg = ok_message(r)
        return ok, msg

    def stp(type_id, body, answer):
        return ok_message(ws.call(STP, type_id, body, answer))

    if TMC:
        # Regression: the program that runs by itself after the reset requests stepper 1's homing while stepper
        # 2's boot homing runs. They must not home at once (axis_config.hpp, may_start_homing()).
        both = wait_log("stepper 1: homed", 60, mark_reset) and wait_log("stepper 2: homed", 1, mark_reset)
        order = [line for line in log[mark_reset:] if "stepper" in line and ("before the homing" in line or ": homed" in line)]
        check("steppers: after the reset the axes home one after the other, stepper 2 first (the program's request waits)",
              both and [n in line for n, line in zip(("2: before", "2: homed", "1: before", "1: homed"), order)] == [True] * 4,
              str([line[line.index("stepper "):][:30] for line in order]))
    until(lambda: not stp_status(0)["homing"], 30)  # the program's FCU_StepperHome after the reset
    if TMC:
        # the program's Stepper1Target (70000) lies beyond the software limit: stepper 1 homes at the positive
        # end, its stroke of 2250 full steps is on the negative side - the axis stays at 0. Manual control on
        # and off makes the position the target.
        ok1, _ = stp(3, struct.pack("<BB", 0, 1), 4)
        ok2 = ws.call(STP, 7, struct.pack("<B", 0), 8)[0] == 1
        standing = until(lambda: not stp_status(0)["moving"], 30)
        ok3, _ = stp(3, struct.pack("<BB", 0, 0), 4)
        limited = stp_status(0)
        check("steppers: the program's target 70000 beyond the software limit does not move the homed axis",
              ok1 and ok2 and standing and ok3 and limited["homed"] and limited["position"] == 0
              and limited["stroke"] == (-2250 * 16, 0), str(limited))
    st0 = stp_status(0)
    if TMC:
        check("steppers: status answers; the TMC2209 model answers, DIAG wired", st0["tmc_ok"] and st0["has_diag"], str(st0))
    else:
        check("steppers: status answers; no TMC2209 in the emulator", not st0["tmc_ok"] and st0["has_diag"] == (args.revision != 1), str(st0))
    ok, msg = stp(5, struct.pack("<Bi", 0, 100), 6)
    check("steppers: no move without manual control", not ok and "manual" in msg, msg)
    ok, msg = stp_settings(0, True, (0, 1000, 1800, 1))
    check("steppers: a profile the step timer cannot make is refused", not ok and "start rate" in msg, msg)
    ok, msg = stp(3, struct.pack("<BB", 0, 1), 4)
    check("steppers: manual control on (drivers enabled)", ok and stp_status(0)["manual"] and stp_status(0)["enabled"], msg)
    if TMC:
        ok, msg = stp(5, struct.pack("<Bi", 0, 100), 6)
        check("steppers: a move beyond the software limit is refused", not ok and "software limit" in msg
              and stp_status(0)["position"] == 0, msg)
    # The moves: the timer-paced DMA of both chips is modelled (rto5s' STM32H5_TIM with the H5's GPDMA
    # or the H7's DMA1/DMAMUX1); the edge timing itself is tested tick-exactly on the host (rto5s
    # timer_stepper_test).
    moves = ((0, 1600), (1, -2400))
    for shape, steps in moves:  # linear forward, sigmoid back
        ok, msg = stp_settings(0, True, (200, 4000, 20000, shape))
        check(f"steppers: profile {'linear' if shape == 0 else 'sigmoid'} taken"
              + ("" if TMC else " (the TMC2209 settings kept without the chip)"), ("does not answer" in msg) and not ok or ok, msg)
        p0 = stp_status(0)["position"]
        ok, msg = stp(5, struct.pack("<Bi", 0, steps), 6)
        check(f"steppers: move {steps} micro steps started", ok, msg)
        moving = stp_status(0)["moving"]
        p1 = until(lambda: (lambda s: (s["position"],) if not s["moving"] else None)(stp_status(0)), 20)
        p1 = p1[0] if p1 else None
        check(f"steppers: {steps} steps done, the position counts every one", moving and p1 == p0 + steps, f"{p0} -> {p1}")
    if moves:
        ok, msg = stp_settings(0, True, (200, 2000, 2000, 1))
        p0 = stp_status(0)["position"]
        stp(5, struct.pack("<Bi", 0, 20000), 6)
        until(lambda: stp_status(0)["position"] > p0 + 100, 20)
        ok = ws.call(STP, 7, struct.pack("<B", 0), 8)[0] == 1  # StopResponse: ok only
        s = stp_status(0)
        time.sleep(0.5)
        check("steppers: stop ends a move at once, the steps done count", ok and not s["moving"] and p0 < s["position"] < p0 + 20000
              and stp_status(0)["position"] == s["position"], f"{p0} -> {s['position']}")
    else:
        ok = ws.call(STP, 7, struct.pack("<B", 0), 8)[0] == 1
        check("steppers: stop answers", ok)
    # Homing in the direction of positive steps (the sign as in a manual move), 2 s timeout: the axis stands
    # near the positive end stop (stepper 1 homes there, the moves above went that way), the negative one
    # is ~9 s away - a homing the wrong way times out. Twice: after a move of positive steps (DIR high)
    # and after one of negative steps (DIR low). Regression: VACTUAL's sign is opposite to the STEP/DIR
    # direction on the board (the model as measured), and DIR was left as the last move set it - only the
    # negated VACTUAL together with DIR low for every homing passes both.
    for after_steps in (None, -1600):
        if after_steps is not None:
            ok, msg = stp(5, struct.pack("<Bi", 0, after_steps), 6)
            until(lambda: not stp_status(0)["moving"], 20)
        ok, msg = stp(9, struct.pack("<BhBHB", 0, 200, 100, 2000, 0), 10)  # no measurement
        dir_was = "high" if after_steps is None else "low"
        check(f"steppers: homing started (DIR {dir_was} before)", ok, msg)
        r = until(lambda: (lambda s: s["result"] if not s["homing"] else None)(stp_status(0)), 20)
        if TMC:
            check(f"steppers: homing with the TMC2209 model reaches the end stop in the sign's direction (DIR {dir_was} before): Done, homed",
                  r == 1 and stp_status(0)["homed"], str(r))
        else:
            check("steppers: homing without a TMC2209 fails (result 3: error), not homed", r == 3 and not stp_status(0)["homed"], str(r))
            break
    pos = stp_status(0)["position"]
    ok, msg = stp(3, struct.pack("<BB", 0, 0), 4)
    check("steppers: manual control off; the register target is the position (no jump)",
          ok and not stp_status(0)["manual"] and holding(mb, STEPPER1_TARGET, 2) == [(pos >> 16) & 0xFFFF, pos & 0xFFFF],
          f"position {pos}, target {holding(mb, STEPPER1_TARGET, 2)}")
finally:
    for c in (ws, mb):
        if c is not None:
            c.close()
    stop.set()
    proc.kill()
    proc.wait()
    card_dir.cleanup()
    # also when the test ended with an exception: the firmware's side of it
    print("--- firmware log (plc, sd, errors):" if sys.exc_info()[0] is None else "--- firmware log (the test ended early):")
    for line in log if sys.exc_info()[0] is None else log[-60:]:
        if sys.exc_info()[0] is not None or "plc" in line or "sd:" in line or "ERR" in line:
            print("  " + line)
print("RESULT:", "PASS" if failures == 0 else f"FAIL ({failures})")
sys.exit(1 if failures else 0)
